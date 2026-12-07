//! The report on USERDATA too, as the phone's firmware keeps a pstore record: `xxl/pstore.txt`
//! (ferrite-ui-xxl's `GET /api/pstore`). A restart by the keys (the PMIC's) or a battery pulled
//! loses DRAM, and so the pstore; the eMMC keeps it. As uart_boot's `storage`: mounted for each
//! write (the card's controller loses its state in the sleep), written under a temporary name,
//! renamed, unmounted.

use alloc::format;
use core::cell::UnsafeCell;

use exynos_5410_ext4::PartitionBlocks;
use exynos_5410_ext4::ext4_rs::{self, Ext4, MountOptions};
use exynos_5410_ext4::userdata::{self, Verdict};
use exynos_5410_rs::drivers::mmc::{self, Mmc, PartitionWriter, WriterError};
use exynos_5410_rs::gpt::{self, Entry};
use linked_list_allocator::LockedHeap;

#[global_allocator]
static ALLOCATOR: LockedHeap = LockedHeap::empty();

const HEAP_BYTES: usize = 4 << 20;

#[repr(C, align(64))]
struct Region<const N: usize>(UnsafeCell<[u8; N]>);

// SAFETY: one user at a time: everything here runs on CPU0, polled.
unsafe impl<const N: usize> Sync for Region<N> {}

static HEAP: Region<HEAP_BYTES> = Region(UnsafeCell::new([0; HEAP_BYTES]));
const BOUNCE_BYTES: usize = 64 * 1024;
static BOUNCE: Region<BOUNCE_BYTES> = Region(UnsafeCell::new([0; BOUNCE_BYTES]));

const OPTIONS: MountOptions = MountOptions { cache_blocks: 64, commit_blocks: 256 };
/// The card's address, as SBOOT gives it.
const RCA: u16 = 1;
const MAX_ENTRIES: usize = 40;
const EMPTY: Entry = Entry { type_guid: [0; 16], first: 0, last: 0, attributes: 0, name: [0; gpt::NAME_LEN] };

const DIR: &str = "/xxl";
const FILE: &str = "pstore.txt";

/// Why the report was not written. Printed with `{:?}`.
#[derive(Clone, Copy, Debug)]
#[allow(dead_code)]
pub enum Error {
    Card(mmc::Error),
    Gpt,
    NotOurs(Verdict),
    Writer(WriterError),
    Ext4(ext4_rs::Error),
}

impl From<ext4_rs::Error> for Error {
    fn from(error: ext4_rs::Error) -> Self {
        Self::Ext4(error)
    }
}

/// Gives the allocator its region. Once, after the MMU is on.
pub fn init() {
    // SAFETY: the heap's only use, before anything allocates.
    unsafe { ALLOCATOR.lock().init(HEAP.0.get().cast(), HEAP_BYTES) };
}

/// Writes `text` as `xxl/pstore.txt`.
pub fn save(text: &[u8]) -> Result<(), Error> {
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
    // SAFETY: one user at a time; the device, and so the borrow, is dropped by the unmount.
    let bounce: &'static mut [u8] = unsafe { &mut *BOUNCE.0.get() };
    let device = PartitionBlocks::new(writer, bounce, || 0).ok_or(Error::Gpt)?;
    // The card's transfers are polled: each future is ready on its first poll.
    exynos_5410_ext4::block_on(async {
        let mut fs = Ext4::mount(device, OPTIONS).await?;
        let result = async {
            if fs.lookup(DIR).await?.is_none() {
                fs.mkdir(DIR).await?;
            }
            let (file, temporary) = (format!("{DIR}/{FILE}"), format!("{DIR}/{FILE}.new"));
            if fs.lookup(&temporary).await?.is_some() {
                fs.remove(&temporary).await?;
            }
            let ino = fs.create(&temporary).await?;
            fs.write_at(ino, 0, text).await?;
            if fs.lookup(&file).await?.is_some() {
                fs.remove(&file).await?;
            }
            fs.rename(&temporary, &file).await?;
            fs.sync().await
        }
        .await;
        let unmounted = fs.unmount().await;
        result?;
        unmounted?;
        Ok(())
    })
}
