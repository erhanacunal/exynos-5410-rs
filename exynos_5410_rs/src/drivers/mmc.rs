//! The eMMC, through the Synopsys DesignWare MMC controller channel 0 (`dw_mmc.0`): reads only.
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
//! status), `CMD17` and `CMD18` (read blocks; the multiple one ends with the controller's own
//! `CMD12`). None can change the card's contents, and without `CMD6` the user area is the only
//! hardware partition reachable.
//!
//! # Transfer
//!
//! Polled, the CPU reading the controller's FIFO; no DMA and no interrupts, so the caches need
//! no maintenance.
//!
//! One core at a time: a transfer is a sequence of accesses to shared registers.

use core::arch::asm;

use crate::{mmio, soc};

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
/// `SDMMC_CLKSEL`, Exynos's sample and drive phase selection (`dw_mmc.h:57`).
const CLKSEL: usize = soc::MMC0_BASE + 0x09C;

/// `CLKGATE_IP_FSYS` (CMU + 0x10944, `regs-clock.h:477`); channel 0's gate is bit 12
/// (`clock-exynos5410.c`, "dwmci" of `dw_mmc.0`).
const CLKGATE_IP_FSYS: usize = soc::CMU_BASE + 0x1_0944;
const GATE_MMC0: u32 = 1 << 12;

const CTRL_USE_IDMAC: u32 = 1 << 25;
const CTRL_DMA_ENABLE: u32 = 1 << 5;
const CTRL_INT_ENABLE: u32 = 1 << 4;
const CTRL_FIFO_RESET: u32 = 1 << 1;
const CLKENA_ENABLE: u32 = 1 << 0;
const BMOD_IDMAC_ENABLE: u32 = 1 << 7;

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

/// Every command this driver can send. None of them can change the card's contents.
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
}

impl Command {
    const fn flags(self) -> u32 {
        let (index, extra) = match self {
            Self::SendExtCsd => (8, CMD_DAT_EXP),
            Self::SendStatus => (13, 0),
            Self::ReadSingleBlock => (17, CMD_DAT_EXP),
            Self::ReadMultipleBlock => (18, CMD_DAT_EXP | CMD_SEND_STOP),
        };
        index
            | extra
            | CMD_START
            | CMD_USE_HOLD_REG
            | CMD_PRV_DAT_WAIT
            | CMD_RESP_EXP
            | CMD_RESP_CRC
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
        let offset = if mmio::read(VERID) & 0xFFFF < VERID_240A {
            FIFO_OFFSET
        } else {
            FIFO_240A_OFFSET
        };
        Ok(Self {
            fifo: soc::MMC0_BASE + offset,
            fifo_64: hdata == HDATA_64,
        })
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
        if buffer.is_empty()
            || !buffer.len().is_multiple_of(BLOCK_SIZE)
            || buffer.len() > u32::MAX as usize
        {
            return Err(Error::BadLength);
        }
        let command = if buffer.len() == BLOCK_SIZE {
            Command::ReadSingleBlock
        } else {
            Command::ReadMultipleBlock
        };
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
