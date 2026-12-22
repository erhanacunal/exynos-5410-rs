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
//! The saved application, booted at power-on ([`crate`]): `ferrite/ferrite.bin`, the UART's
//! wire header followed by the image, so the CRC it was checked against is kept with it (the
//! 4412 crate's `uart_boot` keeps it so, and ferrite-ui-xxl's `PUT /api/firmware` writes it
//! so). The one before stays as `ferrite/ferrite.old`.
//!
//! | Bytes | Content |
//! |---|---|
//! | 8 | `EXYNBOOT` |
//! | 4 | length, little-endian |
//! | 4 | CRC-32 (IEEE, as zlib's) of the image, little-endian |
//! | length | the image |
//!
//! Besides those, anything anywhere on USERDATA, for the system that is started from it (its
//! `/bin`, `/sbin`, `/usr/lib`, ...): a whole tree unpacked from a tar archive ([`unpack`],
//! `POST /tree`), and single files and directories written, removed and listed by path
//! ([`put`], [`make_directory`], [`delete`], [`describe`]: `/fs/<path>`), all done by
//! [`crate::tree`] on the mounted file system. These write a file
//! in place, after removing the one that was there: a power loss can leave it cut short, and
//! the tree half unpacked. Send it again.
//!
//! And the file system itself made anew ([`format`], `POST /format`), which erases all of the
//! above.
//!
//! Other than by [`format`], USERDATA is used only when it is ours, `exynos5410`'s ext4 (`exynos_5410_ext4::userdata`):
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

/// The saved application's folder, its file, and the one before.
pub const SAVED_DIR: &str = "/ferrite";
pub const SAVED_FILE: &str = "ferrite.bin";
pub const SAVED_OLD: &str = "ferrite.old";
/// The saved application's header: `EXYNBOOT`, the length, the CRC.
const SAVED_HEADER: usize = 16;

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
    /// The saved application's header is not `EXYNBOOT`, or its length out of range.
    BadHeader,
    /// The saved application's bytes don't match the CRC saved with them: the CRC found.
    BadCrc(u32),
    /// The archive is damaged, or holds a name that is no path below the root.
    Archive(crate::archive::Error),
    /// A path that names nothing below the root, or is too long.
    BadPath,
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

/// USERDATA as a block device, when the partition's verdict is one `allowed` takes, with what
/// its superblock held.
fn device(allowed: impl Fn(Verdict) -> bool) -> Result<(PartitionBlocks<'static>, userdata::Inspection), Error> {
    let card = Mmc::new().map_err(Error::Card)?;
    let mut entries = [EMPTY; MAX_ENTRIES];
    let (header, count) = gpt::read(|lba, block| card.read_blocks(lba, block), &mut entries).map_err(|_| Error::Gpt)?;
    let entries = &entries[..count.min(MAX_ENTRIES)];
    let inspection = userdata::inspect(&card, entries).map_err(Error::Card)?;
    if !allowed(inspection.verdict) {
        return Err(Error::NotOurs(inspection.verdict));
    }
    let entry = inspection.entry.ok_or(Error::NotOurs(inspection.verdict))?;
    let writer = PartitionWriter::new(card, RCA, entry.name(), entry.first, entry.last, header.last_usable)
        .map_err(Error::Writer)?;
    // SAFETY: one user at a time (see `Region`); the device, and so the borrow, is dropped by
    // the caller (an unmount, or the format's end) before the next call.
    let bounce: &'static mut [u8] = unsafe { &mut *BOUNCE.0.get() };
    let device = PartitionBlocks::new(writer, bounce, || 0).ok_or(Error::Gpt)?;
    Ok((device, inspection))
}

/// Mounts USERDATA, runs `work`, unmounts.
fn with_fs<T>(work: impl AsyncFnOnce(&mut Fs) -> Result<T, Error>) -> Result<T, Error> {
    let (device, _) = device(|verdict| verdict == Verdict::Ours)?;
    // The card's transfers are polled: each future is ready on its first poll.
    exynos_5410_ext4::block_on(async {
        let mut fs = Ext4::mount(device, OPTIONS).await?;
        let result = work(&mut fs).await;
        let unmounted = fs.unmount().await;
        let value = result?;
        unmounted?;
        Ok(value)
    })
}

/// What [`format`] did.
#[derive(Clone, Copy, Debug)]
pub struct Formatted {
    /// Whether what it erased was a file system of ours (else someone else's, or none).
    pub was_ours: bool,
    /// Blocks of 4 KiB it wrote, and the file system's free ones after.
    pub written: u64,
    pub free: u64,
    pub blocks: u64,
}

/// Formats USERDATA as our ext4, ERASING everything on it: a file system of ours as much as
/// anyone else's, the saved application and `system/` with it. Refused only where the
/// partition is not where this phone has it ([`Verdict::Refused`]). The new file system is
/// mounted once, to show that it is one. `entropy` goes into its UUID, with what the
/// superblock held before.
pub fn format(entropy: u64) -> Result<Formatted, Error> {
    let (mut device, inspection) = device(|verdict| !matches!(verdict, Verdict::Refused(_)))?;
    let mut seed = Vec::new();
    seed.extend_from_slice(&entropy.to_le_bytes());
    if let Some(superblock) = inspection.superblock {
        seed.extend_from_slice(&superblock.label);
    }
    // A UUID that differs on each format, which is all it needs: RFC 4122 version 4, variant 1.
    let mut uuid = [0u8; 16];
    for (index, word) in uuid.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        seed.push(index as u8);
        word.copy_from_slice(&crate::crc::crc32(&seed).to_le_bytes());
    }
    uuid[6] = (uuid[6] & 0x0F) | 0x40;
    uuid[8] = (uuid[8] & 0x3F) | 0x80;
    exynos_5410_ext4::block_on(async {
        ext4_rs::format(&mut device, &userdata::format_options(uuid)).await?;
        let written = device.stats().blocks_written;
        let fs = Ext4::mount(device, OPTIONS).await?;
        let stats = fs.stats();
        fs.unmount().await?;
        Ok(Formatted {
            was_ours: inspection.verdict == Verdict::Ours,
            written,
            free: stats.free_blocks,
            blocks: stats.blocks,
        })
    })
}

fn path(name: &str) -> String {
    format!("{}/{}", DIR, name)
}

fn saved_path(name: &str) -> String {
    format!("{}/{}", SAVED_DIR, name)
}

/// Fills `data` from `ino` at `at`, all of it, or `NotFound` if the file ends first.
async fn read_exact(fs: &mut Fs, ino: u32, at: u64, data: &mut [u8]) -> Result<(), Error> {
    let mut done = 0;
    while done < data.len() {
        let read = fs.read_at(ino, at + done as u64, &mut data[done..]).await?;
        if read == 0 {
            return Err(Error::NotFound);
        }
        done += read;
    }
    Ok(())
}

/// The saved application read into the start of `stage` and checked against its CRC: its
/// length and CRC.
pub fn read_saved(stage: &mut [u8]) -> Result<(usize, u32), Error> {
    with_fs(async |fs| {
        let ino = fs.lookup(&saved_path(SAVED_FILE)).await?.ok_or(Error::NotFound)?;
        let mut header = [0u8; SAVED_HEADER];
        read_exact(fs, ino, 0, &mut header).await?;
        let word = |at: usize| u32::from_le_bytes(header[at..at + 4].try_into().unwrap_or_default());
        let (len, want) = (word(8) as usize, word(12));
        if &header[..8] != crate::MAGIC_BOOT || len == 0 || len > stage.len() {
            return Err(Error::BadHeader);
        }
        read_exact(fs, ino, SAVED_HEADER as u64, &mut stage[..len]).await?;
        let got = crate::crc::crc32(&stage[..len]);
        if got != want {
            return Err(Error::BadCrc(got));
        }
        Ok((len, want))
    })
}

/// Saves `image`, whose CRC is `crc`, as the application to boot: written whole under a
/// temporary name first, then the one before renamed to [`SAVED_OLD`] and this one in its place.
pub fn save(image: &[u8], crc: u32) -> Result<(), Error> {
    with_fs(async |fs| {
        if fs.lookup(SAVED_DIR).await?.is_none() {
            fs.mkdir(SAVED_DIR).await?;
        }
        let temporary = saved_path(".ferrite.new");
        if fs.lookup(&temporary).await?.is_some() {
            fs.remove(&temporary).await?;
        }
        let ino = fs.create(&temporary).await?;
        let mut header = [0u8; SAVED_HEADER];
        header[..8].copy_from_slice(crate::MAGIC_BOOT);
        header[8..12].copy_from_slice(&(image.len() as u32).to_le_bytes());
        header[12..].copy_from_slice(&crc.to_le_bytes());
        fs.write_at(ino, 0, &header).await?;
        for (index, piece) in image.chunks(PIECE).enumerate() {
            fs.write_at(ino, (SAVED_HEADER + index * PIECE) as u64, piece).await?;
        }
        fs.sync().await?;
        let (file, old) = (saved_path(SAVED_FILE), saved_path(SAVED_OLD));
        if fs.lookup(&file).await?.is_some() {
            if fs.lookup(&old).await?.is_some() {
                fs.remove(&old).await?;
            }
            fs.rename(&file, &old).await?;
        }
        fs.rename(&temporary, &file).await?;
        fs.sync().await?;
        Ok(())
    })
}

/// The whole of `DIR/name`.
pub fn read_file(name: &str) -> Result<Vec<u8>, Error> {
    with_fs(async |fs| {
        let ino = fs.lookup(&path(name)).await?.ok_or(Error::NotFound)?;
        let size = fs.metadata(ino).await?.size as usize;
        let mut data = vec![0u8; size];
        let mut done = 0;
        while done < size {
            let read = fs.read_at(ino, done as u64, &mut data[done..]).await?;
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
    with_fs(async |fs| {
        if fs.lookup(DIR).await?.is_none() {
            fs.mkdir(DIR).await?;
        }
        let temporary = format!("{}/.{}.new", DIR, name);
        if fs.lookup(&temporary).await?.is_some() {
            fs.remove(&temporary).await?;
        }
        let ino = fs.create(&temporary).await?;
        for (index, piece) in data.chunks(PIECE).enumerate() {
            fs.write_at(ino, (index * PIECE) as u64, piece).await?;
        }
        fs.sync().await?;
        fs.rename(&temporary, &path(name)).await?;
        fs.sync().await?;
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

pub use crate::tree::Unpacked;

impl From<crate::tree::Error> for Error {
    fn from(error: crate::tree::Error) -> Self {
        match error {
            crate::tree::Error::Archive(error) => Self::Archive(error),
            crate::tree::Error::BadPath => Self::BadPath,
            crate::tree::Error::Fs(error) => error.into(),
        }
    }
}

/// Unpacks the tar archive `tar` below `base` ([`crate::tree::unpack`]).
pub fn unpack(tar: &[u8], base: &str) -> Result<Unpacked, Error> {
    with_fs(async |fs| Ok(crate::tree::unpack(fs, tar, base).await?))
}

/// Makes the file at `path` hold `data`, making its directories if needed.
pub fn put(path: &str, data: &[u8]) -> Result<(), Error> {
    with_fs(async |fs| Ok(crate::tree::put(fs, path, data).await?))
}

/// Makes the directory at `path` and the ones above it.
pub fn make_directory(path: &str) -> Result<(), Error> {
    with_fs(async |fs| Ok(crate::tree::make_directory(fs, path).await?))
}

/// Removes the file, or the empty directory, at `path`.
pub fn delete(path: &str) -> Result<(), Error> {
    with_fs(async |fs| Ok(crate::tree::delete(fs, path).await?))
}

/// What is at `path`, as text of at most about `room` bytes ([`crate::tree::describe`]).
pub fn describe(path: &str, room: usize) -> Result<String, Error> {
    with_fs(async |fs| Ok(crate::tree::describe(fs, path, room).await?))
}
