//! ext4 on the eMMC's USERDATA partition, through [`ext4_rs`] (journaled; it formats its own
//! file systems), as the Exynos 4412 sibling crate's ext4 crate does.
//!
//! A crate of its own, not a feature of `exynos_5410_rs`: `ext4_rs` needs `alloc`, and a feature
//! one application turns on would reach every application of the workspace.
//!
//! - [`PartitionBlocks`] is the [`BlockDevice`] `ext4_rs` needs: 4 KiB blocks of one partition,
//!   counted from its start, through a [`PartitionWriter`], so nothing outside the partition
//!   can be reached. Every write returns once the card has programmed it (its own cache is never
//!   turned on), so [`flush`](BlockDevice::flush) has nothing left to do.
//! - [`userdata`] decides whether USERDATA is ours, or must be formatted first.
//!
//! The IDMAC needs buffers on cache lines in DRAM: the caller's buffer is used as it is when it
//! is one, otherwise the data goes through the bounce buffer, a piece at a time.

#![no_std]
#![warn(missing_docs)]

pub mod userdata;

pub use ext4_rs;
use ext4_rs::{BlockDevice, IoError};

use exynos_5410_rs::cpu;
use exynos_5410_rs::drivers::mmc::{self, PartitionWriter};
use exynos_5410_rs::soc;

/// Bytes of an ext4 block.
pub const BLOCK_BYTES: usize = ext4_rs::BLOCK_SIZE;
const SECTORS: u64 = (BLOCK_BYTES / mmc::BLOCK_SIZE) as u64;

/// What the device has done so far.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Read calls, and the blocks they read.
    pub reads: u32,
    #[allow(missing_docs)]
    pub blocks_read: u64,
    /// Write calls, and the blocks they wrote.
    pub writes: u32,
    #[allow(missing_docs)]
    pub blocks_written: u64,
    /// Blocks that went through the bounce buffer.
    pub bounced: u64,
    /// Reads and writes the card failed, and the last failure.
    pub errors: u32,
    #[allow(missing_docs)]
    pub last_error: Option<mmc::Error>,
}

/// One partition as an ext4 device. See the crate documentation.
pub struct PartitionBlocks<'a> {
    writer: PartitionWriter,
    bounce: &'a mut [u8],
    blocks: u64,
    clock: fn() -> u32,
    stats: Stats,
    /// transfers awaited (`set_async`)
    #[cfg(feature = "embassy")]
    asynch: bool,
}

fn dma_ok(buffer: &[u8]) -> bool {
    let start = buffer.as_ptr() as usize;
    let line = cpu::dcache_line();
    start.is_multiple_of(line)
        && buffer.len().is_multiple_of(line)
        && start >= soc::DRAM_BASE
        && start + buffer.len() <= soc::DRAM_NS_END
}

impl<'a> PartitionBlocks<'a> {
    /// The partition `writer` was made for. `bounce`: whole 4 KiB blocks, on a cache line, in
    /// DRAM (64 KiB or more keeps unaligned transfers fast); `None` otherwise. `clock` gives
    /// seconds since 1970 for timestamps (0 when unknown).
    pub fn new(writer: PartitionWriter, bounce: &'a mut [u8], clock: fn() -> u32) -> Option<Self> {
        if bounce.is_empty() || !bounce.len().is_multiple_of(BLOCK_BYTES) || !dma_ok(bounce) {
            return None;
        }
        let blocks = writer.bounds().1 / SECTORS;
        Some(Self {
            writer,
            bounce,
            blocks,
            clock,
            stats: Stats::default(),
            #[cfg(feature = "embassy")]
            asynch: false,
        })
    }

    /// What the device has done so far.
    pub const fn stats(&self) -> Stats {
        self.stats
    }

    fn sector(&self, block: u64, bytes: usize) -> Result<u64, IoError> {
        let count = (bytes / BLOCK_BYTES) as u64;
        if bytes == 0 || !bytes.is_multiple_of(BLOCK_BYTES) || block + count > self.blocks {
            return Err(IoError);
        }
        Ok(block * SECTORS)
    }

    fn failed(&mut self, result: Result<(), mmc::Error>) -> Result<(), IoError> {
        result.map_err(|error| {
            self.stats.errors += 1;
            self.stats.last_error = Some(error);
            IoError
        })
    }
}

impl PartitionBlocks<'_> {
    /// Its transfers awaited from now on (the IDMAC's interrupt; feature `embassy`), or
    /// polled (until then: at boot, before interrupts and executors run).
    #[cfg(feature = "embassy")]
    pub fn set_async(&mut self, on: bool) {
        self.asynch = on;
    }

    async fn read_sectors(&mut self, sector: u64, buf: &mut [u8]) -> Result<(), mmc::Error> {
        #[cfg(feature = "embassy")]
        if self.asynch {
            return self.writer.read_async(sector, buf).await;
        }
        self.writer.read(sector, buf)
    }

    async fn write_sectors(&mut self, sector: u64, data: &[u8]) -> Result<(), mmc::Error> {
        #[cfg(feature = "embassy")]
        if self.asynch {
            return self.writer.write_async(sector, data).await;
        }
        self.writer.write(sector, data)
    }

    /// As [`read_sectors`](Self::read_sectors), from the bounce buffer: `len` bytes.
    async fn read_bounced(&mut self, sector: u64, len: usize) -> Result<(), mmc::Error> {
        let bounce = core::mem::take(&mut self.bounce);
        let result = self.read_sectors(sector, &mut bounce[..len]).await;
        self.bounce = bounce;
        result
    }

    async fn write_bounced(&mut self, sector: u64, len: usize) -> Result<(), mmc::Error> {
        let bounce = core::mem::take(&mut self.bounce);
        let result = self.write_sectors(sector, &bounce[..len]).await;
        self.bounce = bounce;
        result
    }
}

impl BlockDevice for PartitionBlocks<'_> {
    async fn read(&mut self, block: u64, buf: &mut [u8]) -> Result<(), IoError> {
        let sector = self.sector(block, buf.len())?;
        self.stats.reads += 1;
        self.stats.blocks_read += (buf.len() / BLOCK_BYTES) as u64;
        if dma_ok(buf) {
            let result = self.read_sectors(sector, buf).await;
            return self.failed(result);
        }
        let step = self.bounce.len();
        let mut at = sector;
        for chunk in buf.chunks_mut(step) {
            let result = self.read_bounced(at, chunk.len()).await;
            self.failed(result)?;
            chunk.copy_from_slice(&self.bounce[..chunk.len()]);
            self.stats.bounced += (chunk.len() / BLOCK_BYTES) as u64;
            at += (chunk.len() / mmc::BLOCK_SIZE) as u64;
        }
        Ok(())
    }

    async fn write(&mut self, block: u64, data: &[u8]) -> Result<(), IoError> {
        let sector = self.sector(block, data.len())?;
        self.stats.writes += 1;
        self.stats.blocks_written += (data.len() / BLOCK_BYTES) as u64;
        if dma_ok(data) {
            let result = self.write_sectors(sector, data).await;
            return self.failed(result);
        }
        let step = self.bounce.len();
        let mut at = sector;
        for chunk in data.chunks(step) {
            self.bounce[..chunk.len()].copy_from_slice(chunk);
            let result = self.write_bounced(at, chunk.len()).await;
            self.failed(result)?;
            self.stats.bounced += (chunk.len() / BLOCK_BYTES) as u64;
            at += (chunk.len() / mmc::BLOCK_SIZE) as u64;
        }
        Ok(())
    }

    async fn flush(&mut self) -> Result<(), IoError> {
        // A write returns once the card has programmed the blocks.
        Ok(())
    }

    fn blocks(&self) -> u64 {
        self.blocks
    }

    fn now(&self) -> u32 {
        (self.clock)()
    }
}

/// Runs `future` to its end on this core, polling it (no executor: at boot, in a test, in a
/// bootloader). With polled transfers every future here ends at its first poll; an awaited
/// one is polled again and again until its interrupt has come.
pub fn block_on<F: core::future::Future>(future: F) -> F::Output {
    let mut future = core::pin::pin!(future);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    loop {
        if let core::task::Poll::Ready(v) = future.as_mut().poll(&mut cx) {
            return v;
        }
        core::hint::spin_loop();
    }
}
