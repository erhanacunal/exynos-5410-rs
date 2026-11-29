//! A DesignWare MMC controller set up from reset by this code, as an SDIO host: channel 1, the
//! WiFi chip's bus ([`DwMmc::wifi`]). (Channel 0, the eMMC, is used as SBOOT leaves it:
//! [`mmc`](super::mmc).)
//!
//! From the vendor kernel: `drivers/mmc/host/dw_mmc.c` and `dw_mmc.h` (`dw_mci_setup_bus`,
//! `mci_send_cmd`, `dw_mci_ctrl_reset`, the FIFO), `mach-exynos/dev-dwmci.c` (`CLKSEL` gets the
//! board's `sdr_timing`), `mach-exynos/board-universal5410-mmc.c` (`universal5410_dwmci1_pdata`:
//! `sdr_timing` 0x81020000, FIFO depth 0x80, 4-bit bus) and `clock-exynos5410.c` (`sclk_mmc1`:
//! `CLKSRC_FSYS[7:4]`, `CLKDIV_FSYS1[19:16]` and its `[31:24]` pre-divider, gate
//! `CLKSRC_MASK_FSYS` bit 4; the controller's own gate `CLKGATE_IP_FSYS` bit 13).
//!
//! # Clock
//!
//! The card clock is taken from the 24 MHz crystal (`XXTI`, source 0), undivided: a rate that
//! does not depend on how SBOOT set the PLLs. The controller divides it by `CLKSEL[26:24] + 1`
//! (2 with the board's `sdr_timing`: 12 MHz, `bus_hz` in Linux's terms), then by `2 × CLKDIV`
//! (or not at all for `CLKDIV` 0). So: 400 kHz to identify the card, up to 12 MHz for data.
//!
//! Faster takes EPLL ([`with_epll`](DwMmc::with_epll)), as the kernel does for this channel
//! (`exynos5_mmc_clock_init`; its `exynos_dwmci_clk_rates_for_epll` pairs a 50 MHz card clock
//! with 100 MHz in): source 7, divided by `CLKDIV_FSYS1` to at most the rate given. SBOOT leaves
//! EPLL off (`CON0` 0x00b00205), so [`init`](DwMmc::init) starts it at the kernel's 400 MHz
//! ([`clock::start_epll_400mhz`]) if it is not running.
//!
//! Transfers are polled, through the FIFO; no DMA, no interrupts. One core at a time.

use core::arch::asm;

use crate::drivers::mct::Mct;
use crate::{clock, mmio, soc};

const CTRL: usize = 0x000;
const PWREN: usize = 0x004;
const CLKDIV: usize = 0x008;
const CLKSRC: usize = 0x00C;
const CLKENA: usize = 0x010;
const TMOUT: usize = 0x014;
const CTYPE: usize = 0x018;
const BLKSIZ: usize = 0x01C;
const BYTCNT: usize = 0x020;
const INTMASK: usize = 0x024;
const CMDARG: usize = 0x028;
const CMD: usize = 0x02C;
const RESP0: usize = 0x030;
const RINTSTS: usize = 0x044;
const STATUS: usize = 0x048;
const FIFOTH: usize = 0x04C;
const VERID: usize = 0x06C;
const HCON: usize = 0x070;
const UHS_REG: usize = 0x074;
const BMOD: usize = 0x080;
const CLKSEL: usize = 0x09C;
/// Exynos additions (`mach-exynos/dev-dwmci.c:31-50`): `DDR200_RDDQS_EN` holds, besides the
/// HS400-style strobe enable (bit 0), `RXDATA_START_BIT_SEL` (bit 1) and the transmit CRC timer;
/// `DDR200_DLINE_CTRL` the delay lines.
const DDR200_RDDQS_EN: usize = 0x110;
const DDR200_DLINE_CTRL: usize = 0x118;

const CLKSRC_FSYS: usize = soc::CMU_BASE + 0x1_0244;
const CLKSRC_MASK_FSYS: usize = soc::CMU_BASE + 0x1_0340;
const CLKDIV_FSYS1: usize = soc::CMU_BASE + 0x1_054C;
const CLKGATE_IP_FSYS: usize = soc::CMU_BASE + 0x1_0944;

const CTRL_RESET: u32 = 1 << 0;
const CTRL_FIFO_RESET: u32 = 1 << 1;
const CTRL_DMA_RESET: u32 = 1 << 2;
const CTRL_INT_ENABLE: u32 = 1 << 4;
const CTRL_DMA_ENABLE: u32 = 1 << 5;
const CTRL_USE_IDMAC: u32 = 1 << 25;
const CTRL_RESETS: u32 = CTRL_RESET | CTRL_FIFO_RESET | CTRL_DMA_RESET;
const CLKENA_ENABLE: u32 = 1 << 0;
const BMOD_IDMAC_ENABLE: u32 = 1 << 7;
const CTYPE_4BIT: u32 = 1 << 0;

const INT_EBE: u32 = 1 << 15;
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
const CMD_ERRORS: u32 = INT_RTO | INT_RCRC | INT_RESP_ERR | INT_HLE;
const DATA_ERRORS: u32 = INT_DRTO | INT_DCRC | INT_HTO | INT_SBE | INT_EBE | INT_HLE | INT_FRUN;

const CMD_START: u32 = 1 << 31;
const CMD_USE_HOLD_REG: u32 = 1 << 29;
const CMD_UPD_CLK: u32 = 1 << 21;
const CMD_INIT: u32 = 1 << 15;
const CMD_PRV_DAT_WAIT: u32 = 1 << 13;
const CMD_DAT_WR: u32 = 1 << 10;
const CMD_DAT_EXP: u32 = 1 << 9;
const CMD_RESP_CRC: u32 = 1 << 8;
const CMD_RESP_EXP: u32 = 1 << 6;

const STATUS_FCNT_SHIFT: u32 = 17;
const STATUS_FCNT_MASK: u32 = 0x1FFF;
const STATUS_BUSY: u32 = 1 << 9;

const HCON_HDATA_SHIFT: u32 = 7;
const HCON_HDATA_MASK: u32 = 0x7;
const HDATA_64: u32 = 2;
const VERID_240A: u32 = 0x240A;

/// FIFO depth in words (`fifo_depth`).
const FIFO_DEPTH: u32 = 0x80;
/// `dw_mci_init`'s default: burst 8 (`MSIZE` 2), receive watermark depth/2 - 1, transmit depth/2.
const FIFOTH_DEFAULT: u32 = (2 << 28) | ((FIFO_DEPTH / 2 - 1) << 16) | (FIFO_DEPTH / 2);
/// What the kernel writes to `DDR200_RDDQS_EN` for every timing but HS200 DDR
/// (`DWMCI_DDR200_RDDQS_EN_DEF`): CRC timer fast limit 0x12 and initial value 0x14, start bit
/// select and strobe off. SBOOT leaves 0x121500.
pub const RDDQS_EN_DEFAULT: u32 = (0x12 << 16) | (0x14 << 8);
/// `DWMCI_DDR200_DLINE_CTRL_DEF`: FIFO clock delay 2, read strobe delay 0x40.
pub const DLINE_CTRL_DEFAULT: u32 = (2 << 16) | 0x40;
/// Channel 1's `sdr_timing`.
pub const WIFI_CLKSEL: u32 = 0x8102_0000;

/// `CLKSRC_FSYS` sources: the crystal, `mout_epll` (`exynos5_clkset_group`).
const SOURCE_XXTI: u32 = 0;
const SOURCE_EPLL: u32 = 7;

/// Turns a stuck controller or card into an error instead of a hang, µs.
const TIMEOUT_US: u64 = 1_000_000;

/// Why a host operation failed. Hex values are the raw interrupt status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A reset of the controller did not finish: `CTRL`.
    Reset(u32),
    /// The controller did not take a clock update or a command.
    NotTaken,
    /// The command failed or got no answer.
    Command(u32),
    /// A data transfer failed.
    Data(u32),
    /// Nothing happened in time.
    Timeout(u32),
    /// A buffer too long, or a block size of 0.
    BadLength,
    /// No divider gives a rate at or below the one asked for.
    RateTooLow(u32),
    /// EPLL was asked for but is off, unlocked or not selected: `EPLL_CON0`.
    NoEpll(u32),
}

/// What a command expects back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    /// A 48-bit response with a CRC.
    Short,
    /// A 48-bit response without a valid CRC (R4, the answer to `CMD5`).
    ShortRaw,
}

/// A `CMD53` (or any data command): its index, argument, block size and whether it moves
/// several blocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    #[allow(missing_docs)]
    pub index: u8,
    #[allow(missing_docs)]
    pub argument: u32,
    /// Bytes per block; the whole length in byte mode.
    pub block_size: usize,
    /// Several blocks.
    pub multiple: bool,
}

/// The controller's registers that matter, and the clock setup, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    #[allow(missing_docs)]
    pub gate_open: bool,
    #[allow(missing_docs)]
    pub clksrc_fsys: u32,
    #[allow(missing_docs)]
    pub clksrc_mask_fsys: u32,
    #[allow(missing_docs)]
    pub clkdiv_fsys1: u32,
    /// `VERID`, `HCON`, `CTRL`, `CLKENA`, `CLKDIV`, `CLKSEL`, `CTYPE`, `STATUS`, `UHS_REG`,
    /// `DDR200_RDDQS_EN`, `DDR200_DLINE_CTRL`; zeros if the gate is closed.
    pub registers: [u32; 11],
}

/// One DW MMC channel used as a host this code sets up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DwMmc {
    base: usize,
    channel: u8,
    clksel: u32,
    uhs: u32,
    rddqs: u32,
    /// With EPLL, the highest rate into the controller; 0 for the crystal.
    epll_max_hz: u32,
}

fn wait(mut ready: impl FnMut() -> bool) -> bool {
    let mct = Mct::new();
    let begin = mct.micros();
    while !ready() {
        if mct.micros() - begin > TIMEOUT_US {
            return false;
        }
    }
    true
}

impl DwMmc {
    /// Channel 1, the WiFi chip's SDIO bus.
    pub const fn wifi() -> Self {
        Self {
            base: soc::MMC0_BASE + 0x1_0000,
            channel: 1,
            clksel: WIFI_CLKSEL,
            uhs: 0,
            rddqs: RDDQS_EN_DEFAULT,
            epll_max_hz: 0,
        }
    }

    /// The same channel clocked from EPLL, divided to at most `max_hz` into the controller
    /// (before `CLKSEL`'s divider), for [`init`](Self::init) to set up.
    pub const fn with_epll(self, max_hz: u32) -> Self {
        Self { epll_max_hz: max_hz, ..self }
    }

    /// The same channel with another `DDR200_RDDQS_EN` for [`init`](Self::init) to write.
    pub const fn with_rddqs(self, rddqs: u32) -> Self {
        Self { rddqs, ..self }
    }

    /// The same channel with another `CLKSEL` (sample phase bits 0-2, drive phase 16-18, divider
    /// 24-26) for [`init`](Self::init) to write.
    pub const fn with_clksel(self, clksel: u32) -> Self {
        Self { clksel, ..self }
    }

    /// The same channel with a `UHS_REG` (bit 0: 1.8 V signalling, which the kernel sets for this
    /// channel since its capabilities name UHS modes; bit 16: DDR) for [`init`](Self::init) to
    /// write.
    pub const fn with_uhs(self, uhs: u32) -> Self {
        Self { uhs, ..self }
    }

    fn reg(&self, offset: usize) -> usize {
        self.base + offset
    }

    fn gate_bit(&self) -> u32 {
        1 << (12 + u32::from(self.channel))
    }

    /// The controller and its clocks, as read; changes nothing.
    pub fn state(&self) -> State {
        let gate_open = mmio::read(CLKGATE_IP_FSYS) & self.gate_bit() != 0;
        let registers = if gate_open {
            [VERID, HCON, CTRL, CLKENA, CLKDIV, CLKSEL, CTYPE, STATUS, UHS_REG, DDR200_RDDQS_EN, DDR200_DLINE_CTRL]
                .map(|r| mmio::read(self.reg(r)))
        } else {
            [0; 11]
        };
        State {
            gate_open,
            clksrc_fsys: mmio::read(CLKSRC_FSYS),
            clksrc_mask_fsys: mmio::read(CLKSRC_MASK_FSYS),
            clkdiv_fsys1: mmio::read(CLKDIV_FSYS1),
            registers,
        }
    }

    fn divider_fields(&self) -> (u32, u32) {
        if self.channel == 1 { (16, 24) } else { (0, 8) }
    }

    /// The clock into the controller (`sclk_dwmci`), Hz, as the CMU has it now: 0 for a source
    /// this does not know.
    pub fn source_hz(&self) -> u32 {
        let source = (mmio::read(CLKSRC_FSYS) >> (4 * u32::from(self.channel))) & 0xF;
        let input = match source {
            SOURCE_XXTI => soc::FIN_HZ,
            SOURCE_EPLL => clock::epll_hz(),
            _ => 0,
        };
        let (div, pre) = self.divider_fields();
        let divider = mmio::read(CLKDIV_FSYS1);
        input / (((divider >> div) & 0xF) + 1) / (((divider >> pre) & 0xFF) + 1)
    }

    /// The controller's input after `CLKSEL`'s divider, Hz.
    pub fn bus_hz(&self) -> u32 {
        self.source_hz() / (((self.clksel >> 24) & 7) + 1)
    }

    /// Sets the channel up from reset: its clock from the crystal or EPLL, gate open, controller reset,
    /// interrupts masked and off, no DMA, `CLKSEL`, card power on, 1-bit bus, clock stopped.
    /// Call [`set_clock`](Self::set_clock) next.
    pub fn init(&self) -> Result<(), Error> {
        let n = 4 * u32::from(self.channel);
        let (div, pre) = self.divider_fields();
        let (source, ratio, pre_ratio) = if self.epll_max_hz == 0 {
            (SOURCE_XXTI, 1, 1)
        } else {
            if clock::epll_hz() == 0 && !clock::start_epll_400mhz() {
                return Err(Error::NoEpll(clock::epll_con().0));
            }
            let epll = clock::epll_hz();
            if epll == 0 {
                return Err(Error::NoEpll(clock::epll_con().0));
            }
            let total = epll.div_ceil(self.epll_max_hz);
            let ratio = total.clamp(1, 16);
            let pre_ratio = total.div_ceil(ratio);
            if pre_ratio > 256 {
                return Err(Error::RateTooLow(self.epll_max_hz));
            }
            (SOURCE_EPLL, ratio, pre_ratio)
        };
        // Dividers first, so that the faster source never reaches the controller undivided.
        mmio::modify(CLKDIV_FSYS1, (0xF << div) | (0xFF << pre), ((ratio - 1) << div) | ((pre_ratio - 1) << pre));
        mmio::modify(CLKSRC_FSYS, 0xF << n, source << n);
        mmio::modify(CLKSRC_MASK_FSYS, 0, 1 << n);
        mmio::modify(CLKGATE_IP_FSYS, 0, self.gate_bit());

        mmio::modify(self.reg(CTRL), 0, CTRL_RESETS);
        if !wait(|| mmio::read(self.reg(CTRL)) & CTRL_RESETS == 0) {
            return Err(Error::Reset(mmio::read(self.reg(CTRL))));
        }
        mmio::write(self.reg(RINTSTS), u32::MAX);
        mmio::write(self.reg(INTMASK), 0);
        mmio::modify(
            self.reg(CTRL),
            CTRL_INT_ENABLE | CTRL_DMA_ENABLE | CTRL_USE_IDMAC,
            0,
        );
        mmio::modify(self.reg(BMOD), BMOD_IDMAC_ENABLE, 0);
        mmio::write(self.reg(TMOUT), u32::MAX);
        mmio::write(self.reg(FIFOTH), FIFOTH_DEFAULT);
        mmio::write(self.reg(CLKSEL), self.clksel);
        mmio::write(self.reg(UHS_REG), self.uhs);
        mmio::write(self.reg(DDR200_RDDQS_EN), self.rddqs);
        mmio::write(self.reg(DDR200_DLINE_CTRL), DLINE_CTRL_DEFAULT);
        mmio::write(self.reg(CLKSRC), 0);
        mmio::write(self.reg(CTYPE), 0);
        mmio::write(self.reg(PWREN), 1);
        mmio::write(self.reg(CLKENA), 0);
        self.update_clock()
    }

    /// Tells the controller to take `CLKDIV`/`CLKENA` (`mci_send_cmd` with `UPD_CLK`).
    fn update_clock(&self) -> Result<(), Error> {
        mmio::write(self.reg(CMDARG), 0);
        mmio::write(self.reg(CMD), CMD_START | CMD_UPD_CLK | CMD_PRV_DAT_WAIT);
        if !wait(|| mmio::read(self.reg(CMD)) & CMD_START == 0) {
            return Err(Error::NotTaken);
        }
        Ok(())
    }

    /// Sets the card clock to the highest rate not above `hz` and starts it. Returns the rate.
    pub fn set_clock(&self, hz: u32) -> Result<u32, Error> {
        let bus = self.bus_hz();
        let (div, rate) = if hz >= bus {
            (0, bus)
        } else {
            let div = bus.div_ceil(2 * hz);
            if div > 0xFF {
                return Err(Error::RateTooLow(hz));
            }
            (div, bus / (2 * div))
        };
        mmio::write(self.reg(CLKENA), 0);
        self.update_clock()?;
        mmio::write(self.reg(CLKDIV), div);
        self.update_clock()?;
        mmio::write(self.reg(CLKENA), CLKENA_ENABLE);
        self.update_clock()?;
        Ok(rate)
    }

    /// Sets the controller's data bus to 4 bits or 1.
    pub fn set_bus_4bit(&self, four: bool) {
        mmio::write(self.reg(CTYPE), if four { CTYPE_4BIT } else { 0 });
    }

    fn fifo(&self) -> usize {
        let offset = if mmio::read(self.reg(VERID)) & 0xFFFF < VERID_240A {
            0x100
        } else {
            0x200
        };
        self.base + offset
    }

    fn fifo_64(&self) -> bool {
        (mmio::read(self.reg(HCON)) >> HCON_HDATA_SHIFT) & HCON_HDATA_MASK == HDATA_64
    }

    fn send(&self, flags: u32, argument: u32) -> Result<u32, Error> {
        mmio::write(self.reg(RINTSTS), u32::MAX);
        mmio::write(self.reg(CMDARG), argument);
        mmio::write(self.reg(CMD), flags | CMD_START | CMD_USE_HOLD_REG);
        if !wait(|| mmio::read(self.reg(CMD)) & CMD_START == 0) {
            return Err(Error::NotTaken);
        }
        let mut status = 0;
        if !wait(|| {
            status = mmio::read(self.reg(RINTSTS));
            status & (CMD_ERRORS | INT_CMD_DONE) != 0
        }) {
            return Err(Error::Timeout(status));
        }
        if status & CMD_ERRORS != 0 {
            return Err(Error::Command(status));
        }
        Ok(mmio::read(self.reg(RESP0)))
    }

    fn response_flags(response: Response) -> u32 {
        match response {
            Response::Short => CMD_RESP_EXP | CMD_RESP_CRC,
            Response::ShortRaw => CMD_RESP_EXP,
        }
    }

    /// Sends a command without data and returns its 32-bit response. `init` sends the 80 clock
    /// cycles a card needs before its first command.
    pub fn command(
        &self,
        index: u8,
        argument: u32,
        response: Response,
        init: bool,
    ) -> Result<u32, Error> {
        let flags = u32::from(index)
            | Self::response_flags(response)
            | CMD_PRV_DAT_WAIT
            | if init { CMD_INIT } else { 0 };
        let answer = self.send(flags, argument)?;
        if !wait(|| mmio::read(self.reg(STATUS)) & STATUS_BUSY == 0) {
            return Err(Error::Timeout(mmio::read(self.reg(RINTSTS))));
        }
        Ok(answer)
    }

    fn start_data(&self, transfer: Transfer, length: usize, write: bool) -> Result<u32, Error> {
        if transfer.block_size == 0 || length == 0 || length > u32::MAX as usize {
            return Err(Error::BadLength);
        }
        if !wait(|| mmio::read(self.reg(STATUS)) & STATUS_BUSY == 0) {
            return Err(Error::Timeout(mmio::read(self.reg(RINTSTS))));
        }
        mmio::modify(self.reg(CTRL), 0, CTRL_FIFO_RESET);
        if !wait(|| mmio::read(self.reg(CTRL)) & CTRL_FIFO_RESET == 0) {
            return Err(Error::Reset(mmio::read(self.reg(CTRL))));
        }
        mmio::write(self.reg(BLKSIZ), transfer.block_size as u32);
        mmio::write(self.reg(BYTCNT), length as u32);
        let flags = u32::from(transfer.index)
            | CMD_RESP_EXP
            | CMD_RESP_CRC
            | CMD_PRV_DAT_WAIT
            | CMD_DAT_EXP
            | if write { CMD_DAT_WR } else { 0 };
        self.send(flags, transfer.argument)
    }

    /// Puts the controller back in order after a failed transfer, as Linux's
    /// `dw_mci_ctrl_all_reset` and clock update do: the controller, FIFO and DMA reset (which
    /// keeps the registers), the interrupt status cleared, the clock taken again. Without it a
    /// data timeout left the controller refusing the next command (`NotTaken`, `wifi_test`). The
    /// card may still be in its transfer; [`Sdio`](super::sdio::Sdio) aborts it.
    pub fn recover(&self) {
        mmio::modify(self.reg(CTRL), 0, CTRL_RESETS);
        wait(|| mmio::read(self.reg(CTRL)) & CTRL_RESETS == 0);
        mmio::write(self.reg(RINTSTS), u32::MAX);
        let _ = self.update_clock();
    }

    /// Sends a data command that reads `length` bytes and returns at once, for a caller that
    /// watches the bus meanwhile (pins sampled as GPIO). [`end_read`](Self::end_read) after.
    pub fn begin_read(&self, transfer: Transfer, length: usize) -> Result<(), Error> {
        if transfer.block_size == 0 || length == 0 || length > u32::MAX as usize {
            return Err(Error::BadLength);
        }
        mmio::modify(self.reg(CTRL), 0, CTRL_FIFO_RESET);
        if !wait(|| mmio::read(self.reg(CTRL)) & CTRL_FIFO_RESET == 0) {
            return Err(Error::Reset(mmio::read(self.reg(CTRL))));
        }
        mmio::write(self.reg(BLKSIZ), transfer.block_size as u32);
        mmio::write(self.reg(BYTCNT), length as u32);
        mmio::write(self.reg(RINTSTS), u32::MAX);
        mmio::write(self.reg(CMDARG), transfer.argument);
        let flags = u32::from(transfer.index) | CMD_RESP_EXP | CMD_RESP_CRC | CMD_PRV_DAT_WAIT | CMD_DAT_EXP;
        mmio::write(self.reg(CMD), flags | CMD_START | CMD_USE_HOLD_REG);
        Ok(())
    }

    /// Ends what [`begin_read`](Self::begin_read) started: waits for the data's end or an
    /// error, empties the FIFO, and returns the raw interrupt status and the response.
    pub fn end_read(&self) -> (u32, u32) {
        let mut status = 0;
        wait(|| {
            status = mmio::read(self.reg(RINTSTS));
            status & (DATA_ERRORS | INT_DATA_OVER) != 0
        });
        mmio::modify(self.reg(CTRL), 0, CTRL_FIFO_RESET);
        wait(|| mmio::read(self.reg(CTRL)) & CTRL_FIFO_RESET == 0);
        (status, mmio::read(self.reg(RESP0)))
    }

    fn finish_data(&self) -> Result<(), Error> {
        let mut status = 0;
        if !wait(|| {
            status = mmio::read(self.reg(RINTSTS));
            status & (DATA_ERRORS | INT_DATA_OVER) != 0
        }) {
            return Err(Error::Timeout(status));
        }
        if status & DATA_ERRORS != 0 {
            return Err(Error::Data(status));
        }
        if !wait(|| mmio::read(self.reg(STATUS)) & STATUS_BUSY == 0) {
            return Err(Error::Timeout(mmio::read(self.reg(RINTSTS))));
        }
        Ok(())
    }

    /// Runs a data command that reads `buffer`; returns the command's response.
    pub fn read_data(&self, transfer: Transfer, buffer: &mut [u8]) -> Result<u32, Error> {
        let result = self.read_data_once(transfer, buffer);
        if result.is_err() {
            self.recover();
        }
        result
    }

    fn read_data_once(&self, transfer: Transfer, buffer: &mut [u8]) -> Result<u32, Error> {
        let response = self.start_data(transfer, buffer.len(), false)?;
        let (fifo, wide) = (self.fifo(), self.fifo_64());
        let width = if wide { 8 } else { 4 };
        let mut done = 0;
        let mct = Mct::new();
        let mut last = mct.micros();
        while done < buffer.len() {
            // The status before the FIFO count: what came with an error is still taken out of
            // the FIFO into `buffer`, for the caller to look at.
            let status = mmio::read(self.reg(RINTSTS));
            let words = (mmio::read(self.reg(STATUS)) >> STATUS_FCNT_SHIFT) & STATUS_FCNT_MASK;
            if words == 0 {
                if status & DATA_ERRORS != 0 {
                    return Err(Error::Data(status));
                }
                if mct.micros() - last > TIMEOUT_US {
                    return Err(Error::Timeout(status));
                }
                continue;
            }
            last = mct.micros();
            for _ in 0..words {
                let mut word = [0u8; 8];
                if wide {
                    let (low, high) = read64(fifo);
                    word[..4].copy_from_slice(&low.to_le_bytes());
                    word[4..].copy_from_slice(&high.to_le_bytes());
                } else {
                    word[..4].copy_from_slice(&mmio::read(fifo).to_le_bytes());
                }
                let count = (buffer.len() - done).min(width);
                buffer[done..done + count].copy_from_slice(&word[..count]);
                done += count;
                if done == buffer.len() {
                    break;
                }
            }
        }
        self.finish_data()?;
        Ok(response)
    }

    /// Runs a data command that writes `data`; returns the command's response.
    pub fn write_data(&self, transfer: Transfer, data: &[u8]) -> Result<u32, Error> {
        let result = self.write_data_once(transfer, data);
        if result.is_err() {
            self.recover();
        }
        result
    }

    fn write_data_once(&self, transfer: Transfer, data: &[u8]) -> Result<u32, Error> {
        let response = self.start_data(transfer, data.len(), true)?;
        let (fifo, wide) = (self.fifo(), self.fifo_64());
        let width = if wide { 8 } else { 4 };
        let mut done = 0;
        let mct = Mct::new();
        let mut last = mct.micros();
        while done < data.len() {
            let status = mmio::read(self.reg(RINTSTS));
            if status & DATA_ERRORS != 0 {
                return Err(Error::Data(status));
            }
            let used = (mmio::read(self.reg(STATUS)) >> STATUS_FCNT_SHIFT) & STATUS_FCNT_MASK;
            let free = FIFO_DEPTH.saturating_sub(used);
            if free == 0 {
                if mct.micros() - last > TIMEOUT_US {
                    return Err(Error::Timeout(status));
                }
                continue;
            }
            last = mct.micros();
            for _ in 0..free {
                let count = (data.len() - done).min(width);
                let mut word = [0u8; 8];
                word[..count].copy_from_slice(&data[done..done + count]);
                if wide {
                    write64(
                        fifo,
                        u32::from_le_bytes([word[0], word[1], word[2], word[3]]),
                        u32::from_le_bytes([word[4], word[5], word[6], word[7]]),
                    );
                } else {
                    mmio::write(
                        fifo,
                        u32::from_le_bytes([word[0], word[1], word[2], word[3]]),
                    );
                }
                done += count;
                if done == data.len() {
                    break;
                }
            }
        }
        self.finish_data()?;
        Ok(response)
    }
}

/// One 64-bit read of a 64-bit FIFO.
fn read64(address: usize) -> (u32, u32) {
    let (low, high): (u32, u32);
    // SAFETY: `address` is a DW MMC data register, device memory that stays mapped; one 64-bit
    // access as the FIFO needs. `ldrd` needs an even register and the next one: r2, r3.
    unsafe {
        asm!(
            "ldrd r2, r3, [{address}]",
            address = in(reg) address,
            out("r2") low,
            out("r3") high,
            options(nostack, preserves_flags),
        );
    }
    (low, high)
}

/// One 64-bit write to a 64-bit FIFO.
fn write64(address: usize, low: u32, high: u32) {
    // SAFETY: as in `read64`; `strd` from r2, r3.
    unsafe {
        asm!(
            "strd r2, r3, [{address}]",
            address = in(reg) address,
            in("r2") low,
            in("r3") high,
            options(nostack, preserves_flags),
        );
    }
}
