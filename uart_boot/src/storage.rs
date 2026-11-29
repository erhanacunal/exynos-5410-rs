//! Files on USERDATA's ext4, in [`DIR`]: the WiFi settings and the chip's firmware, as the
//! 4412 crate's `uart_boot` keeps them in `system/`.
//!
//! | File | Content |
//! |---|---|
//! | `system/wifi.txt` | `ssid=` and `password=` lines (`#` comments, optional `hostname=`), or the name and passphrase on two lines, as `firmware/wifi/network.txt` |
//! | `system/wififw.bin` | the chip's firmware, `bcmdhd_sta.bin` from the stock system |
//! | `system/wifinv.txt` | its NVRAM, `nvram_net.txt` |
//!
//! They arrive by `POST /system/<NAME>` ([`crate::net`], `tools/httpboot.py --system FILE`).
//! What is missing falls back to what the build put in (`firmware/wifi/`, see `build.rs`).
//!
//! USERDATA is used only when it is ours, `exynos5410`'s ext4 (`exynos_5410_ext4::userdata`):
//! this loader never formats. Each call mounts (replaying the journal if a power loss left a
//! transaction), works and unmounts. A file is written under a temporary name and renamed over
//! the old one, so a power loss leaves the old file or the new one, never a torn one.
//!
//! The allocator, for `ext4_rs` alone, needs the MMU on (its lock uses exclusive accesses):
//! nothing here runs before [`mmu::enable`](exynos_5410_rs::mmu::enable).

use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::UnsafeCell;

use exynos_5410_ext4::ext4_rs::{self, Ext4, MountOptions};
use exynos_5410_ext4::userdata::{self, Verdict};
use exynos_5410_ext4::PartitionBlocks;
use exynos_5410_rs::drivers::mmc::{self, Mmc, PartitionWriter, WriterError};
use exynos_5410_rs::gpt::{self, Entry};
use linked_list_allocator::LockedHeap;

#[global_allocator]
static ALLOCATOR: LockedHeap = LockedHeap::empty();

/// `ext4_rs`'s cache and transaction (small: a few files per call) and the files read.
const HEAP_BYTES: usize = 8 << 20;

#[repr(C, align(64))]
struct Region<const N: usize>(UnsafeCell<[u8; N]>);

// SAFETY: one user at a time: everything here runs on one core, polled.
unsafe impl<const N: usize> Sync for Region<N> {}

static HEAP: Region<HEAP_BYTES> = Region(UnsafeCell::new([0; HEAP_BYTES]));
const BOUNCE_BYTES: usize = 64 * 1024;
static BOUNCE: Region<BOUNCE_BYTES> = Region(UnsafeCell::new([0; BOUNCE_BYTES]));

const OPTIONS: MountOptions = MountOptions { cache_blocks: 64, commit_blocks: 256 };
/// The card's address, as SBOOT gives it.
const RCA: u16 = 1;
const MAX_ENTRIES: usize = 40;
const EMPTY: Entry = Entry { type_guid: [0; 16], first: 0, last: 0, attributes: 0, name: [0; gpt::NAME_LEN] };
/// The longest name `POST /system/<NAME>` takes.
pub const NAME_MAX: usize = 32;
/// Written in pieces, so a transaction may commit between them.
const PIECE: usize = 256 * 1024;

/// The folder, and the files in it.
pub const DIR: &str = "/system";
pub const WIFI_FILE: &str = "wifi.txt";
pub const FIRMWARE_FILE: &str = "wififw.bin";
pub const NVRAM_FILE: &str = "wifinv.txt";

/// Why a file could not be read or written. Printed with `{:?}`, so the fields are read only
/// there.
#[derive(Clone, Copy, Debug)]
#[allow(dead_code)]
pub enum Error {
    /// The card failed, or the GPT could not be read.
    Card(mmc::Error),
    Gpt,
    /// USERDATA is not ours (or not where this phone has it): nothing is written.
    NotOurs(Verdict),
    Writer(WriterError),
    /// The file is not there.
    NotFound,
    Ext4(ext4_rs::Error),
}

impl From<ext4_rs::Error> for Error {
    fn from(error: ext4_rs::Error) -> Self {
        match error {
            ext4_rs::Error::NotFound => Self::NotFound,
            other => Self::Ext4(other),
        }
    }
}

type Fs = Ext4<PartitionBlocks<'static>>;

/// Gives the allocator its region. Once, after the MMU is on.
pub fn init() {
    // SAFETY: the heap's only use, before anything allocates.
    unsafe { ALLOCATOR.lock().init(HEAP.0.get().cast(), HEAP_BYTES) };
}

/// Mounts USERDATA, runs `work`, unmounts.
fn with_fs<T>(work: impl FnOnce(&mut Fs) -> Result<T, Error>) -> Result<T, Error> {
    let card = Mmc::new().map_err(Error::Card)?;
    let mut entries = [EMPTY; MAX_ENTRIES];
    let (header, count) = gpt::read(|lba, block| card.read_blocks(lba, block), &mut entries).map_err(|_| Error::Gpt)?;
    let entries = &entries[..count.min(MAX_ENTRIES)];
    let inspection = userdata::inspect(&card, entries).map_err(Error::Card)?;
    if inspection.verdict != Verdict::Ours {
        return Err(Error::NotOurs(inspection.verdict));
    }
    let entry = inspection.entry.ok_or(Error::NotOurs(inspection.verdict))?;
    let writer = PartitionWriter::new(card, RCA, entry.name(), entry.first, entry.last, header.last_usable)
        .map_err(Error::Writer)?;
    // SAFETY: one user at a time (see `Region`); the device, and so the borrow, is dropped by
    // the unmount below before the next call.
    let bounce: &'static mut [u8] = unsafe { &mut *BOUNCE.0.get() };
    let device = PartitionBlocks::new(writer, bounce, || 0).ok_or(Error::Gpt)?;
    let mut fs = Ext4::mount(device, OPTIONS)?;
    let result = work(&mut fs);
    let unmounted = fs.unmount();
    let value = result?;
    unmounted?;
    Ok(value)
}

fn path(name: &str) -> String {
    format!("{}/{}", DIR, name)
}

/// The whole of `DIR/name`.
pub fn read_file(name: &str) -> Result<Vec<u8>, Error> {
    with_fs(|fs| {
        let ino = fs.lookup(&path(name))?.ok_or(Error::NotFound)?;
        let size = fs.metadata(ino)?.size as usize;
        let mut data = vec![0u8; size];
        let mut done = 0;
        while done < size {
            let read = fs.read_at(ino, done as u64, &mut data[done..])?;
            if read == 0 {
                break;
            }
            done += read;
        }
        data.truncate(done);
        Ok(data)
    })
}

/// Replaces `DIR/name` with `data`, making `DIR` if needed.
pub fn write_file(name: &str, data: &[u8]) -> Result<(), Error> {
    with_fs(|fs| {
        if fs.lookup(DIR)?.is_none() {
            fs.mkdir(DIR)?;
        }
        let temporary = format!("{}/.{}.new", DIR, name);
        if fs.lookup(&temporary)?.is_some() {
            fs.remove(&temporary)?;
        }
        let ino = fs.create(&temporary)?;
        for (index, piece) in data.chunks(PIECE).enumerate() {
            fs.write_at(ino, (index * PIECE) as u64, piece)?;
        }
        fs.sync()?;
        fs.rename(&temporary, &path(name))?;
        fs.sync()?;
        Ok(())
    })
}

/// Whether `name` may be a file in `DIR`: lower case letters, digits, `.`, `-`, `_`, not
/// starting with `.`, at most [`NAME_MAX`] bytes.
pub fn valid_name(name: &[u8]) -> bool {
    !name.is_empty()
        && name.len() <= NAME_MAX
        && name[0] != b'.'
        && name.iter().all(|&c| c.is_ascii_lowercase() || c.is_ascii_digit() || matches!(c, b'.' | b'-' | b'_'))
}
