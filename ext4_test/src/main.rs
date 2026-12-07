//! ext4 on USERDATA, through `exynos_5410_ext4`.
//!
//! At start: the GPT, then [`userdata::inspect`]: what the superblock's place of USERDATA holds
//! (magic, label, features, last mount point) and the rule's verdict. Then:
//!
//! - ours (label `exynos5410`): mounted;
//! - not ours, and USERDATA where this phone has it: the phone asks, and only the `F` key
//!   formats it as ext4 (erasing it), timed, then mounts it; any other key leaves it as it is;
//! - anywhere else: refused, nothing is written.
//!
//! Mounted: the counter in `/boot_count` is read and incremented, an 8 MiB file is written,
//! synced and read back, timed and compared; the root is listed; the file system is checked.
//!
//! Keys after that: `w` the write and read test again, `l` list the root, `c` check, `r`
//! restart, `d` download mode (both unmount first).

#![no_std]
#![no_main]

extern crate alloc;

use alloc::vec;
use core::cell::UnsafeCell;

use exynos_5410_ext4::ext4_rs::{Ext4, Kind, MountOptions};
use exynos_5410_ext4::userdata::{self, Verdict};
use exynos_5410_ext4::{BLOCK_BYTES, PartitionBlocks, ext4_rs};
use exynos_5410_rs::crc32;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::mmc::{Mmc, PartitionWriter};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::gpt::{self, Entry};
use exynos_5410_rs::{BootArgs, console, mmu, println};
use linked_list_allocator::LockedHeap;

exynos_5410_rs::entry!(main);

#[global_allocator]
static ALLOCATOR: LockedHeap = LockedHeap::empty();

/// `ext4_rs`'s cache (4 MiB), its running transaction (up to 4 MiB), the format's buffers,
/// and the test's file data.
const HEAP_BYTES: usize = 24 << 20;

#[repr(C, align(64))]
struct Heap(UnsafeCell<[u8; HEAP_BYTES]>);

// SAFETY: only `run` touches it, once, to hand it to the allocator.
unsafe impl Sync for Heap {}

static HEAP: Heap = Heap(UnsafeCell::new([0; HEAP_BYTES]));

/// The bounce buffer for the device: buffers from the heap are not on cache lines.
const BOUNCE_BYTES: usize = 1 << 20;

#[repr(C, align(64))]
struct Bounce(UnsafeCell<[u8; BOUNCE_BYTES]>);

// SAFETY: as for `Heap`.
unsafe impl Sync for Bounce {}

static BOUNCE: Bounce = Bounce(UnsafeCell::new([0; BOUNCE_BYTES]));

/// The card's address: SBOOT gives it 1 (measured: `CMD13` to 1 answers, to 2 does not).
const RCA: u16 = 1;
const MAX_ENTRIES: usize = 40;
const EMPTY: Entry = Entry { type_guid: [0; 16], first: 0, last: 0, attributes: 0, name: [0; gpt::NAME_LEN] };
/// The test file, and its size.
const TEST_FILE: &str = "/test.bin";
const TEST_BYTES: usize = 8 << 20;
const PIECE: usize = 1 << 20;
const COUNTER_FILE: &str = "/boot_count";

type Fs = Ext4<PartitionBlocks<'static>>;

fn no_clock() -> u32 {
    0
}

fn wait_key() -> u8 {
    let uart = console::uart();
    loop {
        if let Some(key) = uart.try_read_byte() {
            return key;
        }
    }
}

fn halt(text: &str) -> ! {
    println!("{}; r restart, d download", text);
    loop {
        match wait_key() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}

fn rate(bytes: usize, us: u64) -> u64 {
    bytes as u64 * 1_000_000 / 1024 / us.max(1)
}

/// A UUID from the timer and the card: different on each format, which is all it needs.
fn uuid(mct: &Mct, seed: &[u8]) -> [u8; 16] {
    let mut uuid = [0u8; 16];
    let time = mct.micros().to_le_bytes();
    for (i, word) in uuid.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        let mut crc = crc32::update(crc32::START, &time);
        crc = crc32::update(crc, &[i as u8]);
        crc = crc32::update(crc, seed);
        word.copy_from_slice(&crc32::finish(crc).to_le_bytes());
    }
    // RFC 4122 version 4, variant 1.
    uuid[6] = (uuid[6] & 0x0F) | 0x40;
    uuid[8] = (uuid[8] & 0x3F) | 0x80;
    uuid
}

fn pattern(offset: usize, piece: &mut [u8]) {
    for (i, byte) in piece.iter_mut().enumerate() {
        let at = offset + i;
        *byte = (at as u8) ^ ((at >> 8) as u8) ^ ((at >> 16) as u8).wrapping_mul(7);
    }
}

async fn counter(fs: &mut Fs) -> Result<u32, ext4_rs::Error> {
    let ino = match fs.lookup(COUNTER_FILE).await? {
        Some(ino) => ino,
        None => fs.create(COUNTER_FILE).await?,
    };
    let mut raw = [0u8; 4];
    let count = if fs.read_at(ino, 0, &mut raw).await? == 4 { u32::from_le_bytes(raw) } else { 0 } + 1;
    fs.write_at(ino, 0, &count.to_le_bytes()).await?;
    fs.sync().await?;
    Ok(count)
}

async fn write_test(fs: &mut Fs, mct: &Mct) -> Result<(), ext4_rs::Error> {
    let ino = match fs.lookup(TEST_FILE).await? {
        Some(ino) => ino,
        None => fs.create(TEST_FILE).await?,
    };
    let mut piece = vec![0u8; PIECE];
    let begin = mct.micros();
    let mut done = 0;
    while done < TEST_BYTES {
        pattern(done, &mut piece);
        fs.write_at(ino, done as u64, &piece).await?;
        done += PIECE;
    }
    fs.set_len(ino, TEST_BYTES as u64).await?;
    fs.sync().await?;
    let write_us = mct.micros() - begin;

    let begin = mct.micros();
    let mut expected = vec![0u8; PIECE];
    let mut wrong = None;
    done = 0;
    while done < TEST_BYTES {
        let got = fs.read_at(ino, done as u64, &mut piece).await?;
        pattern(done, &mut expected);
        if got != PIECE || piece != expected {
            wrong.get_or_insert(done);
        }
        done += PIECE;
    }
    let read_us = mct.micros() - begin;
    println!(
        "{} MiB: written and synced in {} ms ({} KiB/s), read back in {} ms ({} KiB/s, the comparison included): {}",
        TEST_BYTES >> 20,
        write_us / 1000,
        rate(TEST_BYTES, write_us),
        read_us / 1000,
        rate(TEST_BYTES, read_us),
        match wrong {
            None => "the same",
            Some(_) => "DIFFERS",
        }
    );
    if let Some(at) = wrong {
        println!("  first wrong MiB at byte {}", at);
    }
    Ok(())
}

async fn list(fs: &mut Fs) {
    println!("root:");
    let result = fs.read_dir(ext4_rs::ROOT_INO, |entry| {
        let kind = match entry.kind {
            Kind::Dir => "dir ",
            Kind::File => "file",
            _ => "?   ",
        };
        println!("  {} {}", kind, core::str::from_utf8(entry.name).unwrap_or("?"));
        true
    })
    .await;
    if let Err(error) = result {
        println!("  read_dir: {:?}", error);
    }
}

async fn check(fs: &mut Fs, mct: &Mct) {
    let begin = mct.micros();
    match fs.check().await {
        Ok(report) => {
            println!(
                "check, {} ms: {} dirs, {} files, {} bytes in files, {} blocks and {} inodes used, {} problems",
                (mct.micros() - begin) / 1000,
                report.dirs,
                report.files,
                report.bytes,
                report.used_blocks,
                report.used_inodes,
                report.problems.len()
            );
            for problem in &report.problems {
                println!("  {}", problem);
            }
        }
        Err(error) => println!("check: {:?}", error),
    }
}

fn stats(fs: &Fs) {
    let s = fs.stats();
    let (unclean, replayed) = fs.mount_state();
    println!(
        "ext4: {} blocks of {} bytes ({} MiB), {} free; {} inodes, {} free; was unclean {}, journal replayed {}",
        s.blocks,
        BLOCK_BYTES,
        (s.blocks * BLOCK_BYTES as u64) >> 20,
        s.free_blocks,
        s.inodes,
        s.free_inodes,
        unclean,
        replayed
    );
}

fn main(args: BootArgs) -> ! {
    // The card's transfers are polled: each future is ready on its first poll.
    exynos_5410_ext4::block_on(run(args))
}

async fn run(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== ext4_test ===");
    mmu::enable();
    // SAFETY: the heap's only use, before anything allocates.
    unsafe { ALLOCATOR.lock().init(HEAP.0.get().cast(), HEAP_BYTES) };

    let card = match Mmc::new() {
        Ok(card) => card,
        Err(error) => halt(&alloc::format!("Mmc::new: {:?}", error)),
    };
    let mut entries = [EMPTY; MAX_ENTRIES];
    let (header, count) = match gpt::read(|lba, block| card.read_blocks(lba, block), &mut entries) {
        Ok(found) => found,
        Err(error) => halt(&alloc::format!("GPT: {:?}", error)),
    };
    let entries = &entries[..count.min(MAX_ENTRIES)];

    let inspection = match userdata::inspect(&card, entries) {
        Ok(inspection) => inspection,
        Err(error) => halt(&alloc::format!("reading USERDATA's superblock: {:?}", error)),
    };
    if let Some(entry) = inspection.entry {
        println!(
            "{}: first {}, {} blocks ({} MiB), entry {} of {}",
            entry.name(),
            entry.first,
            entry.blocks(),
            entry.blocks() / 2048,
            entries.iter().position(|e| e.first == entry.first).map_or(0, |i| i + 1),
            entries.len()
        );
    }
    if let Some(sb) = inspection.superblock {
        if sb.blank {
            println!("superblock: blank");
        } else {
            println!(
                "superblock: magic {:#06x}{}, {} blocks of {} bytes, compat {:#x} incompat {:#x} ro_compat {:#x}, label {:?}, last mounted at {:?}",
                sb.magic,
                if sb.is_ext() { " (ext)" } else { "" },
                sb.blocks,
                sb.block_size,
                sb.compat,
                sb.incompat,
                sb.ro_compat,
                sb.label(),
                sb.last_mounted()
            );
        }
    }
    println!("verdict: {:?}", inspection.verdict);

    let entry = match inspection.verdict {
        Verdict::Refused(why) => halt(&alloc::format!("USERDATA is not where this phone has it ({:?}): nothing written", why)),
        _ => inspection.entry.expect("an entry for every verdict but Missing"),
    };
    let writer = match PartitionWriter::new(card, RCA, entry.name(), entry.first, entry.last, header.last_usable) {
        Ok(writer) => writer,
        Err(error) => halt(&alloc::format!("PartitionWriter: {:?}", error)),
    };
    // SAFETY: the bounce buffer's only use, for the device that lives to the end.
    let bounce: &'static mut [u8] = unsafe { &mut *BOUNCE.0.get() };
    let mut device = PartitionBlocks::new(writer, bounce, no_clock).expect("the bounce buffer is on cache lines in DRAM");

    if inspection.verdict == Verdict::Foreign {
        println!("USERDATA is not ours. F formats it as ext4, labelled exynos5410: that ERASES everything on it.");
        println!("Any other key leaves it as it is.");
        let key = wait_key();
        if key != b'F' && key != b'f' {
            halt("left as it is");
        }
        let seed = inspection.superblock.map_or([0; 16], |sb| sb.label);
        let options = userdata::format_options(uuid(&mct, &seed));
        println!("formatting USERDATA...");
        let begin = mct.micros();
        let result = ext4_rs::format(&mut device, &options).await;
        let ms = (mct.micros() - begin) / 1000;
        let s = device.stats();
        match result {
            Ok(()) => println!("formatted in {} ms: {} writes, {} blocks of 4 KiB", ms, s.writes, s.blocks_written),
            Err(error) => halt(&alloc::format!("format: {:?} after {} ms, device {:?}", error, ms, s)),
        }
    }

    let begin = mct.micros();
    let mut fs = match Ext4::mount(device, MountOptions::default()).await {
        Ok(fs) => fs,
        Err(error) => halt(&alloc::format!("mount: {:?}", error)),
    };
    println!("mounted in {} ms", (mct.micros() - begin) / 1000);
    stats(&fs);
    match counter(&mut fs).await {
        Ok(count) => println!("{}: {}", COUNTER_FILE, count),
        Err(error) => println!("{}: {:?}", COUNTER_FILE, error),
    }
    if let Err(error) = write_test(&mut fs, &mct).await {
        println!("write test: {:?}, device {:?}", error, fs.device().stats());
    }
    list(&mut fs).await;
    check(&mut fs, &mct).await;
    stats(&fs);
    println!("device: {:?}", fs.device().stats());

    println!("Keys: w write test, l list, c check, r restart, d download");
    let key = loop {
        match wait_key() {
            b'w' => {
                if let Err(error) = write_test(&mut fs, &mct).await {
                    println!("write test: {:?}", error);
                }
            }
            b'l' => list(&mut fs).await,
            b'c' => check(&mut fs, &mct).await,
            key @ (b'r' | b'd') => break key,
            _ => {}
        }
    };
    // Unmounted, so that the next mount finds it clean.
    match fs.unmount().await {
        Ok(_) => println!("unmounted"),
        Err(error) => println!("unmount: {:?}", error),
    }
    pmu::restart(if key == b'd' { BootMode::Download } else { BootMode::Normal });
}
