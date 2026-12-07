//! The eMMC, through the Synopsys DesignWare MMC controller channel 0 (`dw_mmc.0`): reads, and
//! writes only through a [`PartitionWriter`], bound to one partition the user agreed to write.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-mmc.c` (`universal5410_dwmci0_pdata`:
//! channel 0 is the eMMC, 8-bit bus on GPC0/GPC3, `bus_hz` 160 MHz, FIFO depth 0x80),
//! `drivers/mmc/host/dw_mmc.c` and `dw_mmc.h` (registers and bits, cited as `dw_mmc.h:<line>`),
//! `include/linux/mmc/mmc.h` (commands and the R1 status). The register handling is the read
//! path of the Exynos 4412 sibling crate's driver for the same controller, in this crate's style.
//!
//! # SBOOT's setup
//!
//! The card is not initialized here: SBOOT has just read the boot image from it, so the card is
//! selected and in its transfer state, with clock, bus width and timing set. Nothing of that is
//! changed: no reset (`CMD0`), no supply or bus setting, no `CMD6` (which writes `EXT_CSD`).
//! A card left in another state, as after a failed multiple block read, stays unusable until the
//! phone restarts.
//!
//! # Commands
//!
//! Only these, all listed in the private `Command` type: `CMD8` (read `EXT_CSD`), `CMD13` (read
//! status), `CMD17` and `CMD18` (read blocks), `CMD24` and `CMD25` (write blocks); the multiple
//! ones end with the controller's own `CMD12`. No erase, and no `CMD6`, so the user area is the
//! only hardware partition reachable: the boot partitions, where SBOOT is, cannot be.
//!
//! # What writes can reach
//!
//! Only the blocks of one GPT partition whose name is in [`WRITABLE`], through the
//! [`PartitionWriter`] made for it, which checks every write against the partition's bounds.
//! The writer is refused for a partition that starts before [`PROTECTED_BLOCKS`] (the GPT and
//! what Samsung keeps before the first partition) or that ends past the GPT's last usable
//! block (the backup GPT is after it). Each write returns once the card has programmed it.
//!
//! # Transfer
//!
//! Polled, without interrupts: [`Mmc::read_blocks`] reads the controller's FIFO, the caches need
//! no maintenance; [`Mmc::read_blocks_dma`] and the writer use the IDMAC, with the buffer
//! invalidated (reads) or cleaned (writes) around it.
//!
//! One core at a time: a transfer is a sequence of accesses to shared registers.

use core::arch::asm;

use core::sync::atomic::{AtomicU32, Ordering};

use crate::{cpu, mmio, mmu, soc};

/// Bytes in one block.
pub const BLOCK_SIZE: usize = 512;

const CTRL: usize = soc::MMC0_BASE;
const CLKDIV: usize = soc::MMC0_BASE + 0x008;
const CLKENA: usize = soc::MMC0_BASE + 0x010;
const CTYPE: usize = soc::MMC0_BASE + 0x018;
const BLKSIZ: usize = soc::MMC0_BASE + 0x01C;
const BYTCNT: usize = soc::MMC0_BASE + 0x020;
const INTMASK: usize = soc::MMC0_BASE + 0x024;
const CMDARG: usize = soc::MMC0_BASE + 0x028;
const CMD: usize = soc::MMC0_BASE + 0x02C;
const RESP0: usize = soc::MMC0_BASE + 0x030;
const RINTSTS: usize = soc::MMC0_BASE + 0x044;
const STATUS: usize = soc::MMC0_BASE + 0x048;
const FIFOTH: usize = soc::MMC0_BASE + 0x04C;
const VERID: usize = soc::MMC0_BASE + 0x06C;
const HCON: usize = soc::MMC0_BASE + 0x070;
const BMOD: usize = soc::MMC0_BASE + 0x080;
/// `SDMMC_PLDMND`: any write makes the IDMAC read the descriptors again.
const PLDMND: usize = soc::MMC0_BASE + 0x084;
/// `SDMMC_DBADDR`: the first descriptor.
const DBADDR: usize = soc::MMC0_BASE + 0x088;
const IDSTS: usize = soc::MMC0_BASE + 0x08C;
const IDINTEN: usize = soc::MMC0_BASE + 0x090;
/// The descriptor and the buffer address the IDMAC is at.
const DSCADDR: usize = soc::MMC0_BASE + 0x094;
const BUFADDR: usize = soc::MMC0_BASE + 0x098;
/// `SDMMC_CLKSEL`, Exynos's sample and drive phase selection (`dw_mmc.h:57`).
const CLKSEL: usize = soc::MMC0_BASE + 0x09C;

/// `CLKGATE_IP_FSYS` (CMU + 0x10944, `regs-clock.h:477`); channel 0's gate is bit 12
/// (`clock-exynos5410.c`, "dwmci" of `dw_mmc.0`).
const CLKGATE_IP_FSYS: usize = soc::CMU_BASE + 0x1_0944;
const GATE_MMC0: u32 = 1 << 12;

const CTRL_USE_IDMAC: u32 = 1 << 25;
const CTRL_DMA_ENABLE: u32 = 1 << 5;
const CTRL_INT_ENABLE: u32 = 1 << 4;
const CTRL_DMA_RESET: u32 = 1 << 2;
const CTRL_FIFO_RESET: u32 = 1 << 1;
const CLKENA_ENABLE: u32 = 1 << 0;
const BMOD_IDMAC_ENABLE: u32 = 1 << 7;
/// Fixed bursts, as Linux sets.
const BMOD_FIXED_BURST: u32 = 1 << 1;
const BMOD_SWRESET: u32 = 1 << 0;

/// The IDMAC's status (`dw_mmc.h`): abnormal and normal summaries, card error summary,
/// descriptor unavailable, fatal bus error, receive and transmit done.
const IDSTS_AI: u32 = 1 << 9;
const IDSTS_NI: u32 = 1 << 8;
const IDSTS_CES: u32 = 1 << 5;
const IDSTS_DU: u32 = 1 << 4;
const IDSTS_FBE: u32 = 1 << 2;
const IDSTS_RI: u32 = 1 << 1;
const IDSTS_TI: u32 = 1 << 0;
const IDSTS_ALL: u32 = IDSTS_AI | IDSTS_NI | IDSTS_CES | IDSTS_DU | IDSTS_FBE | IDSTS_RI | IDSTS_TI;
const IDSTS_ERRORS: u32 = IDSTS_CES | IDSTS_DU | IDSTS_FBE;

/// 32-bit descriptor control (`IDMAC_DES0_*`): disable completion interrupt, last, first,
/// chained, owned by the IDMAC.
const DES0_DIC: u32 = 1 << 1;
const DES0_LD: u32 = 1 << 2;
const DES0_FD: u32 = 1 << 3;
const DES0_CH: u32 = 1 << 4;
const DES0_OWN: u32 = 1 << 31;
/// What one descriptor moves (`DW_MCI_DESC_DATA_LENGTH`).
const DESCRIPTOR_BYTES: usize = 0x1000;
/// Descriptors in the chain: one page of them, as Linux has.
const DESCRIPTORS: usize = 256;
const DESCRIPTOR_WORDS: usize = 4;
/// The most one command moves through the IDMAC; longer reads take several.
pub const DMA_CHUNK_BYTES: usize = DESCRIPTORS * DESCRIPTOR_BYTES;

/// `SDMMC_GET_TRANS_MODE`: 0 is the internal DMA; `SDMMC_GET_ADDR_CONFIG`: 64-bit descriptors.
const HCON_TRANS_MODE_SHIFT: u32 = 16;
const HCON_TRANS_MODE_MASK: u32 = 0x3;
const HCON_ADDR_64: u32 = 1 << 27;
/// The FIFO's depth when `FIFOTH` says nothing better: the 4412's measured, and Exynos 5's
/// `fifo-depth` of 0x80 in Linux's device trees.
const FIFO_DEPTH: u32 = 0x80;

const INT_EBE: u32 = 1 << 15;
const INT_ACD: u32 = 1 << 14;
const INT_SBE: u32 = 1 << 13;
const INT_HLE: u32 = 1 << 12;
const INT_FRUN: u32 = 1 << 11;
const INT_HTO: u32 = 1 << 10;
const INT_DRTO: u32 = 1 << 9;
const INT_RTO: u32 = 1 << 8;
const INT_DCRC: u32 = 1 << 7;
const INT_RCRC: u32 = 1 << 6;
const INT_DATA_OVER: u32 = 1 << 3;
const INT_CMD_DONE: u32 = 1 << 2;
const INT_RESP_ERR: u32 = 1 << 1;
/// `DW_MCI_CMD_ERROR_FLAGS`.
const CMD_ERRORS: u32 = INT_RTO | INT_RCRC | INT_RESP_ERR | INT_HLE;
/// `DW_MCI_DATA_ERROR_FLAGS`, plus FIFO overrun, which polling could cause.
const DATA_ERRORS: u32 = INT_DRTO | INT_DCRC | INT_HTO | INT_SBE | INT_EBE | INT_HLE | INT_FRUN;

const CMD_START: u32 = 1 << 31;
const CMD_USE_HOLD_REG: u32 = 1 << 29;
const CMD_PRV_DAT_WAIT: u32 = 1 << 13;
/// The controller sends `CMD12` itself after the last block.
const CMD_SEND_STOP: u32 = 1 << 12;
const CMD_DAT_EXP: u32 = 1 << 9;
/// The data goes to the card.
const CMD_DAT_WR: u32 = 1 << 10;
const CMD_RESP_CRC: u32 = 1 << 8;
const CMD_RESP_EXP: u32 = 1 << 6;

/// `SDMMC_GET_FCNT`: words in the FIFO.
const STATUS_FCNT_SHIFT: u32 = 17;
const STATUS_FCNT_MASK: u32 = 0x1FFF;
/// The card holds the data line low.
const STATUS_BUSY: u32 = 1 << 9;

/// `SDMMC_GET_HDATA_WIDTH`: 1 is a 32-bit FIFO, 2 a 64-bit one.
const HCON_HDATA_SHIFT: u32 = 7;
const HCON_HDATA_MASK: u32 = 0x7;
const HDATA_32: u32 = 1;
const HDATA_64: u32 = 2;
/// From version 2.40a on the FIFO is at 0x200 (`DATA_240A_OFFSET`), before it at 0x100.
const VERID_240A: u32 = 0x240A;
const FIFO_OFFSET: usize = 0x100;
const FIFO_240A_OFFSET: usize = 0x200;

/// `R1_CURRENT_STATE`, bits 9-12.
const R1_STATE_SHIFT: u32 = 9;
const R1_STATE_MASK: u32 = 0xF;
/// `R1_STATE_TRAN`.
pub const STATE_TRANSFER: u32 = 4;
/// `R1_READY_FOR_DATA`.
const R1_READY_FOR_DATA: u32 = 1 << 8;

/// The partitions a [`PartitionWriter`] may be made for: what the user agreed to have written.
pub const WRITABLE: [&str; 1] = ["USERDATA"];
/// Blocks before the first partition (BOTA0 at 8192): the GPT, and what Samsung keeps there.
/// No write reaches them.
pub const PROTECTED_BLOCKS: u64 = 8192;
/// The error bits of an R1 response, 31 `OUT_OF_RANGE` to 16 `CID_CSD_OVERWRITE`, leaving out
/// 25 `CARD_IS_LOCKED`, which reports a state.
const R1_ERRORS: u32 = 0xFDFF_0000;

/// `EXT_CSD` byte offsets (`mmc.h`).
const EXT_CSD_PART_CONFIG: usize = 179;
const EXT_CSD_BUS_WIDTH: usize = 183;
const EXT_CSD_HS_TIMING: usize = 185;
const EXT_CSD_REV: usize = 192;
const EXT_CSD_SEC_CNT: usize = 212;
const EXT_CSD_BOOT_MULT: usize = 226;
/// `EXT_CSD_PART_CONFIG_ACC_MASK`: the hardware partition reads come from; 0 the user area.
const PART_CONFIG_ACCESS_MASK: u8 = 0x7;

/// Turns a stuck controller or card into an error instead of a hang.
const POLL_LIMIT: u32 = 50_000_000;

/// Every command this driver can send. Only the write ones change the card, and only a
/// [`PartitionWriter`] sends them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Command {
    /// `MMC_SEND_EXT_CSD`.
    SendExtCsd,
    /// `MMC_SEND_STATUS`.
    SendStatus,
    /// `MMC_READ_SINGLE_BLOCK`.
    ReadSingleBlock,
    /// `MMC_READ_MULTIPLE_BLOCK`.
    ReadMultipleBlock,
    /// `MMC_WRITE_BLOCK`.
    WriteBlock,
    /// `MMC_WRITE_MULTIPLE_BLOCK`.
    WriteMultipleBlock,
}

impl Command {
    const fn flags(self) -> u32 {
        let (index, extra) = match self {
            Self::SendExtCsd => (8, CMD_DAT_EXP),
            Self::SendStatus => (13, 0),
            Self::ReadSingleBlock => (17, CMD_DAT_EXP),
            Self::ReadMultipleBlock => (18, CMD_DAT_EXP | CMD_SEND_STOP),
            Self::WriteBlock => (24, CMD_DAT_EXP | CMD_DAT_WR),
            Self::WriteMultipleBlock => (25, CMD_DAT_EXP | CMD_DAT_WR | CMD_SEND_STOP),
        };
        index | extra | CMD_START | CMD_USE_HOLD_REG | CMD_PRV_DAT_WAIT | CMD_RESP_EXP | CMD_RESP_CRC
    }
}

/// Why a read failed. Hex values are the controller's raw interrupt status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The controller's clock gate or the card clock is off: SBOOT did not leave it usable.
    ClockOff,
    /// This FIFO width is not supported; `HCON`'s field.
    FifoWidth(u32),
    /// A buffer that is not a whole number of blocks, or too large for one transfer.
    BadLength,
    /// The controller did not take the command.
    CommandNotTaken,
    /// The command failed, or got no answer.
    Command(u32),
    /// The card reported an error in its response.
    Card(u32),
    /// The transfer failed.
    Data(u32),
    /// Nothing happened within the time limit.
    Timeout(u32),
    /// The controller has no IDMAC, or one with 64-bit descriptors. Holds `HCON`.
    NoIdmac(u32),
    /// A DMA buffer that does not start and end on a cache line, or is not in DRAM.
    BadBuffer,
    /// The IDMAC stopped on an error, or did not finish in time.
    Dma(DmaState),
    /// A write outside the writer's partition, or before [`PROTECTED_BLOCKS`]. Holds the block.
    Protected(u64),
    /// After a write the card did not come back to its transfer state. Holds its last status.
    NotReady(u32),
}

/// Why a [`PartitionWriter`] was not made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WriterError {
    /// The partition's name is not in [`WRITABLE`].
    NotWritable,
    /// It starts before [`PROTECTED_BLOCKS`], ends past the GPT's last usable block, is empty,
    /// or lies past what 32-bit block addresses reach.
    BadBounds,
    /// The card is not in its transfer state at that address. Holds the status, or the error.
    Card(Error),
}

/// Where a DMA transfer stood when it failed, as raw registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DmaState {
    /// `RINTSTS`.
    pub rintsts: u32,
    /// `IDSTS`.
    pub idsts: u32,
    /// Bits 29:17 count the words left in the FIFO.
    pub status: u32,
    /// The descriptor the IDMAC was at, and the chain's start to compare it with.
    pub dscaddr: u32,
    /// `DBADDR`.
    pub dbaddr: u32,
    /// The address it was writing.
    pub bufaddr: u32,
}

fn dma_state() -> DmaState {
    DmaState {
        rintsts: mmio::read(RINTSTS),
        idsts: mmio::read(IDSTS),
        status: mmio::read(STATUS),
        dscaddr: mmio::read(DSCADDR),
        dbaddr: mmio::read(DBADDR),
        bufaddr: mmio::read(BUFADDR),
    }
}

/// The descriptor chain. Only [`Mmc::read_blocks_dma`] touches it, one call at a time.
#[repr(C, align(64))]
struct Descriptors([AtomicU32; DESCRIPTORS * DESCRIPTOR_WORDS]);

static DESCRIPTORS_RING: Descriptors = Descriptors([const { AtomicU32::new(0) }; DESCRIPTORS * DESCRIPTOR_WORDS]);

/// `FIFOTH` for 512-byte blocks (`dw_mci_adjust_fifoth`): the burst is the largest of 1 to 256
/// words that divides both a block and the free half of the FIFO, the receive watermark one
/// less than it.
const fn fifoth_for_blocks(fifo_width: u32, depth: u32) -> u32 {
    const SIZES: [u32; 8] = [1, 4, 8, 16, 32, 64, 128, 256];
    let block_words = BLOCK_SIZE as u32 / fifo_width;
    let tx_wmark = depth / 2;
    let tx_free = depth - tx_wmark;
    let mut index = SIZES.len() - 1;
    let (mut msize, mut rx_wmark) = (0, 1);
    while index > 0 {
        if block_words.is_multiple_of(SIZES[index]) && tx_free.is_multiple_of(SIZES[index]) {
            msize = index as u32;
            rx_wmark = SIZES[index] - 1;
            break;
        }
        index -= 1;
    }
    ((msize & 0x7) << 28) | ((rx_wmark & 0xFFF) << 16) | (tx_wmark & 0xFFF)
}

/// What [`Mmc::read_ext_csd`] finds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExtCsd {
    /// Blocks in the user area.
    pub sectors: u32,
    /// `EXT_CSD_REV`.
    pub revision: u8,
    /// `PARTITION_CONFIG`.
    pub part_config: u8,
    /// `BUS_WIDTH`.
    pub bus_width: u8,
    /// `HS_TIMING`.
    pub hs_timing: u8,
    /// Size of each boot partition, in 128 KiB.
    pub boot_mult: u8,
}

impl ExtCsd {
    /// Whether reads come from the user area, not a boot or RPMB partition.
    pub const fn reads_user_area(&self) -> bool {
        self.part_config & PART_CONFIG_ACCESS_MASK == 0
    }
}

/// The controller's setup, as raw registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ControllerState {
    #[allow(missing_docs)]
    pub verid: u32,
    #[allow(missing_docs)]
    pub hcon: u32,
    #[allow(missing_docs)]
    pub ctrl: u32,
    #[allow(missing_docs)]
    pub bmod: u32,
    #[allow(missing_docs)]
    pub clkena: u32,
    #[allow(missing_docs)]
    pub clkdiv: u32,
    #[allow(missing_docs)]
    pub clksel: u32,
    #[allow(missing_docs)]
    pub ctype: u32,
    #[allow(missing_docs)]
    pub fifoth: u32,
    #[allow(missing_docs)]
    pub status: u32,
    #[allow(missing_docs)]
    pub intmask: u32,
}

fn gate_open() -> bool {
    mmio::read(CLKGATE_IP_FSYS) & GATE_MMC0 != 0
}

/// The controller's registers, or `None` if its clock gate is closed (reading them could hang).
pub fn controller_state() -> Option<ControllerState> {
    if !gate_open() {
        return None;
    }
    Some(ControllerState {
        verid: mmio::read(VERID),
        hcon: mmio::read(HCON),
        ctrl: mmio::read(CTRL),
        bmod: mmio::read(BMOD),
        clkena: mmio::read(CLKENA),
        clkdiv: mmio::read(CLKDIV),
        clksel: mmio::read(CLKSEL),
        ctype: mmio::read(CTYPE),
        fifoth: mmio::read(FIFOTH),
        status: mmio::read(STATUS),
        intmask: mmio::read(INTMASK),
    })
}

/// The card's state from a status word, bits 9-12: [`STATE_TRANSFER`] is the one reads need.
pub const fn card_state(status: u32) -> u32 {
    (status >> R1_STATE_SHIFT) & R1_STATE_MASK
}

/// The eMMC controller, taken over from SBOOT. Holds what it read of the FIFO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mmc {
    fifo: usize,
    fifo_64: bool,
    /// What the polled path leaves in `FIFOTH` (SBOOT's), and what DMA transfers set.
    fifoth: u32,
    dma_fifoth: u32,
}

impl Mmc {
    /// Takes the controller over for polled transfers: turns its DMA and interrupts off,
    /// leaving clock, bus width and timing as they are. Sends nothing to the card.
    pub fn new() -> Result<Self, Error> {
        if !gate_open() || mmio::read(CLKENA) & CLKENA_ENABLE == 0 {
            return Err(Error::ClockOff);
        }
        let hdata = (mmio::read(HCON) >> HCON_HDATA_SHIFT) & HCON_HDATA_MASK;
        if hdata != HDATA_32 && hdata != HDATA_64 {
            return Err(Error::FifoWidth(hdata));
        }
        mmio::write(INTMASK, 0);
        mmio::modify(CTRL, CTRL_USE_IDMAC | CTRL_DMA_ENABLE | CTRL_INT_ENABLE, 0);
        mmio::modify(BMOD, BMOD_IDMAC_ENABLE, 0);
        let offset = if mmio::read(VERID) & 0xFFFF < VERID_240A { FIFO_OFFSET } else { FIFO_240A_OFFSET };
        let fifoth = mmio::read(FIFOTH);
        let fifo_64 = hdata == HDATA_64;
        Ok(Self {
            fifo: soc::MMC0_BASE + offset,
            fifo_64,
            fifoth,
            dma_fifoth: fifoth_for_blocks(if fifo_64 { 8 } else { 4 }, FIFO_DEPTH),
        })
    }

    /// `FIFOTH` as SBOOT left it, and the value DMA transfers use.
    pub const fn fifoth(&self) -> (u32, u32) {
        (self.fifoth, self.dma_fifoth)
    }

    /// Reads whole blocks into `buffer` from block `lba`, as [`read_blocks`](Self::read_blocks)
    /// does, but through the IDMAC. `buffer` must start and end on a cache line and lie in
    /// DRAM, where addresses are physical (the MMU maps DRAM flat). Reads of more than
    /// [`DMA_CHUNK_BYTES`] take one command each. The buffer is dropped from the caches before
    /// and after, and every return stops the engine first.
    pub fn read_blocks_dma(&self, lba: u32, buffer: &mut [u8]) -> Result<(), Error> {
        check_dma_buffer(buffer)?;
        let mut lba = lba;
        for chunk in buffer.chunks_mut(DMA_CHUNK_BYTES) {
            let (start, len) = (chunk.as_ptr() as usize, chunk.len());
            // Before the IDMAC writes: no dirty line may be evicted over its data.
            mmu::invalidate_dcache_range(start, len);
            let result = self.transfer_dma(lba, start, len, false);
            // The engine is stopped by now; lines the CPU fetched meanwhile are stale.
            mmu::invalidate_dcache_range(start, len);
            result?;
            lba += (len / BLOCK_SIZE) as u32;
        }
        Ok(())
    }

    /// One command's worth, in the order of Linux's `dw_mci_submit_data_dma` and
    /// `dw_mci_idmac_start_dma`: the data registers, `FIFOTH`, the DMA interface, the
    /// descriptors, the IDMAC, then the command.
    /// Writes whole blocks from `data` from block `lba` on, through the IDMAC; each command's
    /// worth waits until the card has programmed it. Only [`PartitionWriter`] calls it, after its
    /// own checks; this refuses the protected start by itself too.
    fn write_blocks_dma(&self, lba: u32, data: &[u8], rca: u16) -> Result<(), Error> {
        check_dma_buffer(data)?;
        if u64::from(lba) < PROTECTED_BLOCKS {
            return Err(Error::Protected(u64::from(lba)));
        }
        let mut lba = lba;
        for chunk in data.chunks(DMA_CHUNK_BYTES) {
            let (start, len) = (chunk.as_ptr() as usize, chunk.len());
            // The IDMAC reads DRAM: what the CPU wrote must be there.
            mmu::clean_dcache_range(start, len);
            self.transfer_dma(lba, start, len, true)?;
            self.wait_programmed(rca)?;
            lba += (len / BLOCK_SIZE) as u32;
        }
        Ok(())
    }

    /// After a write: the card holds `DAT0` low while it programs, then must be back in its
    /// transfer state, ready for data (Linux's `mmc_blk_card_busy`).
    fn wait_programmed(&self, rca: u16) -> Result<(), Error> {
        wait(|| mmio::read(STATUS) & STATUS_BUSY == 0)?;
        let mut status = 0;
        for _ in 0..POLL_LIMIT / 1000 {
            status = self.read_status(rca)?;
            if status & R1_READY_FOR_DATA != 0 && card_state(status) == STATE_TRANSFER {
                return Ok(());
            }
        }
        Err(Error::NotReady(status))
    }

    fn transfer_dma(&self, lba: u32, start: usize, length: usize, write: bool) -> Result<(), Error> {
        let result = self.run_dma(lba, start, length, write);
        stop_dma();
        mmio::write(FIFOTH, self.fifoth);
        result
    }

    fn run_dma(&self, lba: u32, start: usize, length: usize, write: bool) -> Result<(), Error> {
        let dma_done = self.start_dma(lba, start, length, write)?;
        let mut polls = 0;
        loop {
            if let Some(result) = dma_progress(dma_done) {
                result?;
                break;
            }
            polls += 1;
            if polls == POLL_LIMIT {
                return Err(Error::Dma(dma_state()));
            }
        }
        if length != BLOCK_SIZE {
            wait(|| mmio::read(RINTSTS) & INT_ACD != 0)?;
        }
        Ok(())
    }

    /// A transfer's start (as [`run_dma`](Self::run_dma) begins): the controller and the IDMAC
    /// set, the command sent; the `IDSTS` bit that ends its data phase.
    fn start_dma(&self, lba: u32, start: usize, length: usize, write: bool) -> Result<u32, Error> {
        wait(|| mmio::read(STATUS) & STATUS_BUSY == 0)?;
        reset_ctrl(CTRL_FIFO_RESET)?;
        mmio::write(BLKSIZ, BLOCK_SIZE as u32);
        mmio::write(BYTCNT, length as u32);
        mmio::write(FIFOTH, self.dma_fifoth);

        let count = length.div_ceil(DESCRIPTOR_BYTES);
        for index in 0..count {
            let bytes = (length - index * DESCRIPTOR_BYTES).min(DESCRIPTOR_BYTES);
            let last = index == count - 1;
            let mut control = DES0_OWN;
            if index == 0 {
                control |= DES0_FD;
            }
            // `dw_mci_prepare_desc32`: all but the last chained, without their interrupt.
            control |= if last { DES0_LD } else { DES0_CH | DES0_DIC };
            let words = &DESCRIPTORS_RING.0[index * DESCRIPTOR_WORDS..][..DESCRIPTOR_WORDS];
            words[0].store(control, Ordering::Relaxed);
            words[1].store(bytes as u32, Ordering::Relaxed);
            words[2].store((start + index * DESCRIPTOR_BYTES) as u32, Ordering::Relaxed);
            words[3].store(words[DESCRIPTOR_WORDS..].as_ptr() as u32, Ordering::Relaxed);
        }
        let ring = DESCRIPTORS_RING.0.as_ptr() as usize;
        mmu::clean_dcache_range(ring, count * DESCRIPTOR_WORDS * 4);

        mmio::modify(CTRL, 0, CTRL_DMA_ENABLE);
        reset_ctrl(CTRL_DMA_RESET)?;
        mmio::modify(BMOD, 0, BMOD_SWRESET);
        // As Linux enables them (a polled transfer's end is seen by them too). The IDMAC's
        // aren't gated by `CTRL_INT_ENABLE`: the async ones close the line at the GIC.
        mmio::write(IDINTEN, IDSTS_NI | IDSTS_RI | IDSTS_TI);
        mmio::write(IDSTS, IDSTS_ALL);
        mmio::write(DBADDR, ring as u32);
        mmio::modify(CTRL, 0, CTRL_USE_IDMAC);
        mmio::modify(BMOD, 0, BMOD_IDMAC_ENABLE | BMOD_FIXED_BURST);
        mmio::write(PLDMND, 1);

        let single = length == BLOCK_SIZE;
        let (command, dma_done) = match (write, single) {
            (false, true) => (Command::ReadSingleBlock, IDSTS_RI),
            (false, false) => (Command::ReadMultipleBlock, IDSTS_RI),
            (true, true) => (Command::WriteBlock, IDSTS_TI),
            (true, false) => (Command::WriteMultipleBlock, IDSTS_TI),
        };
        self.command(command, lba)?;
        Ok(dma_done)
    }

    /// Whether the FIFO is 64 bits wide, rather than 32.
    pub const fn fifo_is_64_bit(&self) -> bool {
        self.fifo_64
    }

    /// Reads the card's status with `CMD13`, addressed to `rca`. SBOOT chose the card's address
    /// and does not say which: a wrong guess gets [`Error::Command`], which does no harm.
    pub fn read_status(&self, rca: u16) -> Result<u32, Error> {
        self.command(Command::SendStatus, u32::from(rca) << 16)?;
        Ok(mmio::read(RESP0))
    }

    /// Reads the card's `EXT_CSD` with `CMD8`.
    pub fn read_ext_csd(&self) -> Result<ExtCsd, Error> {
        let mut raw = [0; BLOCK_SIZE];
        self.transfer(Command::SendExtCsd, 0, &mut raw)?;
        let sec = &raw[EXT_CSD_SEC_CNT..EXT_CSD_SEC_CNT + 4];
        Ok(ExtCsd {
            sectors: u32::from_le_bytes([sec[0], sec[1], sec[2], sec[3]]),
            revision: raw[EXT_CSD_REV],
            part_config: raw[EXT_CSD_PART_CONFIG],
            bus_width: raw[EXT_CSD_BUS_WIDTH],
            hs_timing: raw[EXT_CSD_HS_TIMING],
            boot_mult: raw[EXT_CSD_BOOT_MULT],
        })
    }

    /// Reads whole blocks into `buffer` from block `lba` of the user area. Addresses by block,
    /// as every card over 2 GiB does.
    pub fn read_blocks(&self, lba: u32, buffer: &mut [u8]) -> Result<(), Error> {
        if buffer.is_empty() || !buffer.len().is_multiple_of(BLOCK_SIZE) || buffer.len() > u32::MAX as usize {
            return Err(Error::BadLength);
        }
        let command = if buffer.len() == BLOCK_SIZE { Command::ReadSingleBlock } else { Command::ReadMultipleBlock };
        self.transfer(command, lba, buffer)
    }

    /// Sends a command and waits for its response.
    fn command(&self, command: Command, argument: u32) -> Result<(), Error> {
        mmio::write(RINTSTS, u32::MAX);
        mmio::write(CMDARG, argument);
        mmio::write(CMD, command.flags());
        let mut polls = 0;
        while mmio::read(CMD) & CMD_START != 0 {
            polls += 1;
            if polls == POLL_LIMIT {
                return Err(Error::CommandNotTaken);
            }
        }
        polls = 0;
        loop {
            let status = mmio::read(RINTSTS);
            if status & CMD_ERRORS != 0 {
                return Err(Error::Command(status));
            }
            if status & INT_CMD_DONE != 0 {
                break;
            }
            polls += 1;
            if polls == POLL_LIMIT {
                return Err(Error::Timeout(status));
            }
        }
        let response = mmio::read(RESP0);
        if response & R1_ERRORS != 0 {
            return Err(Error::Card(response));
        }
        Ok(())
    }

    fn transfer(&self, command: Command, argument: u32, buffer: &mut [u8]) -> Result<(), Error> {
        wait(|| mmio::read(STATUS) & STATUS_BUSY == 0)?;
        mmio::modify(CTRL, 0, CTRL_FIFO_RESET);
        wait(|| mmio::read(CTRL) & CTRL_FIFO_RESET == 0)?;
        mmio::write(BLKSIZ, BLOCK_SIZE as u32);
        mmio::write(BYTCNT, buffer.len() as u32);

        self.command(command, argument)?;

        let mut done = 0;
        let mut polls = 0;
        loop {
            let status = mmio::read(RINTSTS);
            if status & DATA_ERRORS != 0 {
                return Err(Error::Data(status));
            }
            let words = (mmio::read(STATUS) >> STATUS_FCNT_SHIFT) & STATUS_FCNT_MASK;
            if words > 0 {
                polls = 0;
                for _ in 0..words {
                    done = self.pull_word(buffer, done);
                }
            } else if done >= buffer.len() && status & INT_DATA_OVER != 0 {
                break;
            } else {
                polls += 1;
                if polls == POLL_LIMIT {
                    return Err(Error::Timeout(status));
                }
            }
        }
        if command == Command::ReadMultipleBlock {
            wait(|| mmio::read(RINTSTS) & INT_ACD != 0)?;
        }
        Ok(())
    }

    /// Takes one FIFO word into `buffer` at `done`; returns the new count.
    fn pull_word(&self, buffer: &mut [u8], done: usize) -> usize {
        let mut word = [0; 8];
        let width = if self.fifo_64 {
            let (low, high): (u32, u32);
            // SAFETY: `fifo` is this controller's data register, device memory that stays
            // mapped; one 64-bit access, as a 64-bit FIFO needs. `ldrd` needs an even register
            // and the next odd one: r2 and r3.
            unsafe {
                asm!(
                    "ldrd r2, r3, [{address}]",
                    address = in(reg) self.fifo,
                    out("r2") low,
                    out("r3") high,
                    options(nostack, preserves_flags),
                );
            }
            word[..4].copy_from_slice(&low.to_le_bytes());
            word[4..].copy_from_slice(&high.to_le_bytes());
            8
        } else {
            word[..4].copy_from_slice(&mmio::read(self.fifo).to_le_bytes());
            4
        };
        let count = buffer.len().saturating_sub(done).min(width);
        buffer[done..done + count].copy_from_slice(&word[..count]);
        done + width
    }
}

/// Writes to one partition, and nowhere else. See the module documentation.
#[derive(Debug)]
pub struct PartitionWriter {
    card: Mmc,
    rca: u16,
    first: u64,
    blocks: u64,
}

impl PartitionWriter {
    /// A writer for the partition `name`, blocks `first..=last` of the user area (from the
    /// GPT, whose last usable block is `last_usable`), on the card at `rca`. Refused unless
    /// `name` is in [`WRITABLE`] and the bounds are as the module documentation says, and the
    /// card answers in its transfer state.
    pub fn new(card: Mmc, rca: u16, name: &str, first: u64, last: u64, last_usable: u64) -> Result<Self, WriterError> {
        if !WRITABLE.contains(&name) {
            return Err(WriterError::NotWritable);
        }
        if first < PROTECTED_BLOCKS || last < first || last > last_usable || last > u64::from(u32::MAX) {
            return Err(WriterError::BadBounds);
        }
        let status = card.read_status(rca).map_err(WriterError::Card)?;
        if card_state(status) != STATE_TRANSFER {
            return Err(WriterError::Card(Error::NotReady(status)));
        }
        Ok(Self { card, rca, first, blocks: last - first + 1 })
    }

    /// The partition's first block, and its size in blocks.
    pub const fn bounds(&self) -> (u64, u64) {
        (self.first, self.blocks)
    }

    fn check(&self, block: u64, bytes: usize) -> Result<u32, Error> {
        let count = (bytes / BLOCK_SIZE) as u64;
        if block.checked_add(count).is_none_or(|end| end > self.blocks) {
            return Err(Error::Protected(self.first + block));
        }
        Ok((self.first + block) as u32)
    }

    /// Writes whole blocks, `block` counted from the partition's start, through the IDMAC:
    /// `data` on cache lines in DRAM. Returns once the card has programmed them.
    pub fn write(&self, block: u64, data: &[u8]) -> Result<(), Error> {
        let lba = self.check(block, data.len())?;
        self.card.write_blocks_dma(lba, data, self.rca)
    }

    /// Reads whole blocks, `block` counted from the partition's start, through the IDMAC.
    pub fn read(&self, block: u64, buffer: &mut [u8]) -> Result<(), Error> {
        let lba = self.check(block, buffer.len())?;
        self.card.read_blocks_dma(lba, buffer)
    }
}

/// A DMA buffer: whole blocks, whole cache lines, in DRAM; and an IDMAC with 32-bit
/// descriptors.
fn check_dma_buffer(buffer: &[u8]) -> Result<(), Error> {
    if buffer.is_empty() || !buffer.len().is_multiple_of(BLOCK_SIZE) || buffer.len() > u32::MAX as usize {
        return Err(Error::BadLength);
    }
    let start = buffer.as_ptr() as usize;
    let line = cpu::dcache_line();
    let in_dram = start >= soc::DRAM_BASE && start + buffer.len() <= soc::DRAM_NS_END;
    if !start.is_multiple_of(line) || !buffer.len().is_multiple_of(line) || !in_dram {
        return Err(Error::BadBuffer);
    }
    let hcon = mmio::read(HCON);
    if (hcon >> HCON_TRANS_MODE_SHIFT) & HCON_TRANS_MODE_MASK != 0 || hcon & HCON_ADDR_64 != 0 {
        return Err(Error::NoIdmac(hcon));
    }
    Ok(())
}

/// Sets reset bits in `CTRL` and waits for them to clear (`dw_mci_ctrl_reset`).
fn reset_ctrl(bits: u32) -> Result<(), Error> {
    mmio::modify(CTRL, 0, bits);
    wait(|| mmio::read(CTRL) & bits == 0)
}

/// Takes the controller back from the IDMAC (`dw_mci_idmac_stop_dma`), the DMA interface off,
/// as [`Mmc::new`] leaves it for polled reads.
fn stop_dma() {
    mmio::write(CTRL, (mmio::read(CTRL) & !(CTRL_USE_IDMAC | CTRL_DMA_ENABLE)) | CTRL_DMA_RESET);
    mmio::write(BMOD, (mmio::read(BMOD) & !(BMOD_IDMAC_ENABLE | BMOD_FIXED_BURST)) | BMOD_SWRESET);
    // A reset that does not finish: the next transfer's own reset reports it.
    let _ = wait(|| mmio::read(CTRL) & CTRL_DMA_RESET == 0);
}

/// One look at a started transfer: None while its data phase goes on, else how it ended.
fn dma_progress(dma_done: u32) -> Option<Result<(), Error>> {
    let status = mmio::read(RINTSTS);
    let dma = mmio::read(IDSTS);
    if status & DATA_ERRORS != 0 {
        return Some(Err(Error::Data(status)));
    }
    if dma & IDSTS_ERRORS != 0 {
        return Some(Err(Error::Dma(dma_state())));
    }
    (status & INT_DATA_OVER != 0 && dma & dma_done != 0).then_some(Ok(()))
}

/// Polls `ready` until it holds, or [`POLL_LIMIT`] times.
fn wait(ready: impl Fn() -> bool) -> Result<(), Error> {
    let mut polls = 0;
    while !ready() {
        polls += 1;
        if polls == POLL_LIMIT {
            return Err(Error::Timeout(mmio::read(RINTSTS)));
        }
    }
    Ok(())
}

/// Async DMA transfers (feature `embassy`): the data phase awaits the controller's interrupt
/// ([`IRQ`], to core 0 through [`irq`](crate::irq): [`on_interrupt`] its handler), the wait
/// for a write to be programmed sleeps between looks. The rest is the polled transfer's. The
/// interrupt is open at the GIC, and the controller's masks (`CTRL_INT_ENABLE`, `INTMASK`) let
/// it through, only while a transfer waits; its handler closes them again ([`irq::register`]
/// once routes it to core 0; the IDMAC's own aren't gated by the controller's switch).
///
/// One async transfer at a time, from any core (a lock); polled ones must not run meanwhile.
#[cfg(feature = "embassy")]
mod asynch {
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicU32, Ordering};
    use core::task::Poll;

    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::mutex::Mutex;
    use embassy_sync::waitqueue::AtomicWaker;
    use embassy_time::{Duration, Instant};

    use super::{
        BLOCK_SIZE, CTRL, CTRL_INT_ENABLE, DATA_ERRORS, DMA_CHUNK_BYTES, Error, FIFOTH, INT_ACD, INT_DATA_OVER,
        INTMASK, Mmc, POLL_LIMIT, PROTECTED_BLOCKS, PartitionWriter, R1_READY_FOR_DATA, RINTSTS, STATE_TRANSFER,
        STATUS, STATUS_BUSY, card_state, check_dma_buffer, dma_progress, dma_state, stop_dma, wait,
    };
    use crate::drivers::gic::Gic;
    use crate::{mmio, mmu};

    /// The vendor kernel's `IRQ_HSMMC0` (`EXYNOS5_IRQ_HSMMC0`, `IRQ_SPI(75)`), `dw_mmc.0`'s.
    pub const IRQ: u16 = 32 + 75;
    /// Longer than any transfer of [`DMA_CHUNK_BYTES`] should take, or a write to program.
    const TIMEOUT: Duration = Duration::from_millis(2000);
    /// Between looks at a card that is programming.
    const BUSY_POLL: Duration = Duration::from_micros(50);

    static WAKER: AtomicWaker = AtomicWaker::new();
    /// One async transfer at a time: the controller and the descriptor ring are one each.
    static LOCK: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());
    static INTERRUPTS: AtomicU32 = AtomicU32::new(0);

    /// Interrupts the async transfers have taken, since the start.
    pub fn interrupts() -> u32 {
        INTERRUPTS.load(Ordering::Relaxed)
    }

    /// The controller's interrupt handler (register it for [`IRQ`]): closes the controller's
    /// interrupts, whatever raised it, and wakes the waiting transfer, which looks at the
    /// status itself.
    pub fn on_interrupt(_id: u16) {
        quiet();
        INTERRUPTS.fetch_add(1, Ordering::Relaxed);
        WAKER.wake();
    }

    /// The controller's interrupts off, and its line at the GIC (the IDMAC's aren't gated by
    /// `CTRL_INT_ENABLE`: a finished transfer's status holds the line up till the next).
    fn quiet() {
        Gic::new().disable_mask(IRQ as usize / 32, 1 << (IRQ % 32));
        mmio::modify(CTRL, CTRL_INT_ENABLE, 0);
        mmio::write(INTMASK, 0);
    }

    /// The line open at the GIC, routed where [`irq::register`](crate::irq::register) put it.
    fn open_line() {
        Gic::new().enable_mask(IRQ as usize / 32, 1 << (IRQ % 32));
    }

    /// A started transfer. Dropped before it is `finished` (its future dropped), it lets the
    /// transfer end, polled, before stopping the IDMAC: the buffer it borrowed may be reused
    /// next. At most one command, 1 MiB.
    struct InFlight {
        dma_done: u32,
        multiple: bool,
        finished: bool,
        fifoth: u32,
    }

    impl Drop for InFlight {
        fn drop(&mut self) {
            quiet();
            if !self.finished {
                let mut polls = 0;
                while dma_progress(self.dma_done).is_none() && polls < POLL_LIMIT {
                    polls += 1;
                }
                if self.multiple {
                    // Nowhere to report it: the next transfer finds the controller as it is.
                    let _ = wait(|| mmio::read(RINTSTS) & INT_ACD != 0);
                }
            }
            stop_dma();
            mmio::write(FIFOTH, self.fifoth);
        }
    }

    /// Awaits the end of the data phase of a started transfer, until `deadline` (looked at
    /// each time it is polled: no timer, so a future polled with any waker works, its caller
    /// polling it again now and then if the interrupt may be lost).
    async fn wait_data(dma_done: u32, deadline: Instant) -> Result<(), Error> {
        poll_fn(|cx| {
            if let Some(result) = dma_progress(dma_done) {
                return Poll::Ready(result);
            }
            if Instant::now() > deadline {
                quiet();
                return Poll::Ready(Err(Error::Dma(dma_state())));
            }
            WAKER.register(cx.waker());
            // The data-over interrupt until it has come; the IDMAC's (`IDINTEN`) ends it.
            let over = if mmio::read(RINTSTS) & INT_DATA_OVER == 0 { INT_DATA_OVER } else { 0 };
            mmio::write(INTMASK, DATA_ERRORS | over);
            mmio::modify(CTRL, 0, CTRL_INT_ENABLE);
            open_line();
            // What finished before the interrupt was on still ends the wait now.
            match dma_progress(dma_done) {
                Some(result) => {
                    quiet();
                    Poll::Ready(result)
                }
                None => Poll::Pending,
            }
        })
        .await
    }

    impl Mmc {
        /// One command's worth, as `transfer_dma`, with the data phase awaited.
        async fn transfer_dma_async(&self, lba: u32, start: usize, length: usize, write: bool) -> Result<(), Error> {
            let multiple = length != BLOCK_SIZE;
            let mut transfer = InFlight { dma_done: 0, multiple, finished: true, fifoth: self.fifoth };
            // (a failed start: the drop stops what was started)
            transfer.dma_done = self.start_dma(lba, start, length, write)?;
            transfer.finished = false;
            let result = wait_data(transfer.dma_done, Instant::now() + TIMEOUT).await;
            // Done, failed or timed out: nothing is left to wait for.
            transfer.finished = true;
            result?;
            if multiple {
                wait(|| mmio::read(RINTSTS) & INT_ACD != 0)?;
            }
            Ok(())
        }

        /// Reads as [`read_blocks_dma`](Self::read_blocks_dma) does, awaiting each MiB instead
        /// of polling for it. Needs the handler for [`IRQ`] and the `embassy` time driver.
        ///
        /// Dropping the future lets the command under way end, polled, then stops; `buffer`
        /// then holds part of the data.
        pub async fn read_blocks_async(&self, lba: u32, buffer: &mut [u8]) -> Result<(), Error> {
            check_dma_buffer(buffer)?;
            let _lock = LOCK.lock().await;
            let mut lba = lba;
            for chunk in buffer.chunks_mut(DMA_CHUNK_BYTES) {
                let (start, len) = (chunk.as_ptr() as usize, chunk.len());
                // Before the IDMAC writes: no dirty line may be evicted over its data.
                mmu::invalidate_dcache_range(start, len);
                let result = self.transfer_dma_async(lba, start, len, false).await;
                // Lines the CPU fetched meanwhile are stale.
                mmu::invalidate_dcache_range(start, len);
                result?;
                lba += (len / BLOCK_SIZE) as u32;
            }
            Ok(())
        }

        /// As `write_blocks_dma`, awaiting the data and sleeping while the card programs.
        async fn write_blocks_async(&self, lba: u32, data: &[u8], rca: u16) -> Result<(), Error> {
            check_dma_buffer(data)?;
            if u64::from(lba) < PROTECTED_BLOCKS {
                return Err(Error::Protected(u64::from(lba)));
            }
            let _lock = LOCK.lock().await;
            let mut lba = lba;
            for chunk in data.chunks(DMA_CHUNK_BYTES) {
                let (start, len) = (chunk.as_ptr() as usize, chunk.len());
                mmu::clean_dcache_range(start, len);
                self.transfer_dma_async(lba, start, len, true).await?;
                self.wait_programmed_async(rca).await?;
                lba += (len / BLOCK_SIZE) as u32;
            }
            Ok(())
        }

        /// As `wait_programmed`, yielding between looks, [`BUSY_POLL`] apart (no timer: polled
        /// with any waker).
        async fn wait_programmed_async(&self, rca: u16) -> Result<(), Error> {
            let deadline = Instant::now() + TIMEOUT;
            while mmio::read(STATUS) & STATUS_BUSY != 0 {
                if Instant::now() > deadline {
                    return Err(Error::Timeout(mmio::read(RINTSTS)));
                }
                pause(BUSY_POLL).await;
            }
            loop {
                let status = self.read_status(rca)?;
                if status & R1_READY_FOR_DATA != 0 && card_state(status) == STATE_TRANSFER {
                    return Ok(());
                }
                if Instant::now() > deadline {
                    return Err(Error::NotReady(status));
                }
                pause(BUSY_POLL).await;
            }
        }
    }

    /// At least `time`, yielding (waking itself) meanwhile: the executor's other tasks run.
    async fn pause(time: Duration) {
        let until = Instant::now() + time;
        poll_fn(|cx| {
            if Instant::now() >= until {
                return Poll::Ready(());
            }
            cx.waker().wake_by_ref();
            Poll::Pending
        })
        .await
    }

    impl PartitionWriter {
        /// As [`write`](Self::write), the transfer awaited: see [`Mmc::read_blocks_async`].
        /// Dropping the future lets the command under way end: part of the blocks written.
        pub async fn write_async(&self, block: u64, data: &[u8]) -> Result<(), Error> {
            let lba = self.check(block, data.len())?;
            self.card.write_blocks_async(lba, data, self.rca).await
        }

        /// As [`read`](Self::read), the transfer awaited.
        pub async fn read_async(&self, block: u64, buffer: &mut [u8]) -> Result<(), Error> {
            let lba = self.check(block, buffer.len())?;
            self.card.read_blocks_async(lba, buffer).await
        }
    }
}

#[cfg(feature = "embassy")]
pub use asynch::{IRQ, interrupts, on_interrupt};
