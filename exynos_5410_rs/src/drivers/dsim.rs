//! DSIM1, the MIPI DSI master that drives the panel: register access, bring-up in video mode,
//! and DCS command writes.
//!
//! [`Dsim::init`] does what the vendor kernel's `s5p_mipi_dsi_enable` does to the controller
//! (`drivers/video/s5p_mipi_dsi.c`: `s5p_mipi_dsi_init_dsim`, `_init_link`, `_set_clock`,
//! `_set_display_mode`, `_set_hs_enable`), with the board's configuration
//! (`mach-exynos/board-universal5410-display.c` `dsim_info`, `dsim_lcd_info`): video mode,
//! burst, 24-bit RGB, 4 data lanes, D-PHY PLL P 3 M 56 S 0 (896 Mbit/s per lane), escape clock
//! 8 MHz. Register layout: `plat-samsung/include/plat/regs-mipidsim.h`, the 5410 cases.
//!
//! Measured: the values this computes for `CONFIG`, `CLKCTRL`, `PLLCTRL`, `TIMEOUT`, `MDRESOL`,
//! `MVPORCH` and `MSYNC` equal those SBOOT leaves. Only `MHPORCH` (the kernel's HFP of 32
//! against SBOOT's 40) and the stop-state counter in `ESCMODE` differ.

use crate::drivers::mct::Mct;
use crate::{mmio, soc};

const STATUS: usize = 0x00;
const SWRST: usize = 0x04;
const CLKCTRL: usize = 0x08;
const TIMEOUT: usize = 0x0C;
const CONFIG: usize = 0x10;
const ESCMODE: usize = 0x14;
const MDRESOL: usize = 0x18;
const MVPORCH: usize = 0x1C;
const MHPORCH: usize = 0x20;
const MSYNC: usize = 0x24;
const INTSRC: usize = 0x2C;
const INTMSK: usize = 0x30;
const PKTHDR: usize = 0x34;
const PAYLOAD: usize = 0x38;
const FIFOCTRL: usize = 0x44;
const PLLCTRL: usize = 0x4C;
/// `S5P_DSIM_PLLTMR` on the 5410 (0x50 is the 5250's).
const PLLTMR: usize = 0x58;
const PHYCTRL: usize = 0x5C;
const PHYTIMING: usize = 0x64;
const PHYTIMING1: usize = 0x68;
const PHYTIMING2: usize = 0x6C;

/// The registers from `STATUS` to `VERSION`, by name and offset.
pub const REGISTERS: [(&str, usize); 29] = [
    ("STATUS", 0x00),
    ("SWRST", 0x04),
    ("CLKCTRL", 0x08),
    ("TIMEOUT", 0x0C),
    ("CONFIG", 0x10),
    ("ESCMODE", 0x14),
    ("MDRESOL", 0x18),
    ("MVPORCH", 0x1C),
    ("MHPORCH", 0x20),
    ("MSYNC", 0x24),
    ("SDRESOL", 0x28),
    ("INTSRC", 0x2C),
    ("INTMSK", 0x30),
    ("PKTHDR", 0x34),
    ("PAYLOAD", 0x38),
    ("RXFIFO", 0x3C),
    ("FIFOTHLD", 0x40),
    ("FIFOCTRL", 0x44),
    ("MEMACCHR", 0x48),
    ("PLLCTRL", 0x4C),
    ("PLLCTRL1", 0x50),
    ("PHYACCHR", 0x54),
    ("PLLTMR", 0x58),
    ("PHYCTRL", 0x5C),
    ("PHYCTRL1", 0x60),
    ("PHYTIMING", 0x64),
    ("PHYTIMING1", 0x68),
    ("PHYTIMING2", 0x6C),
    ("VERSION", 0x70),
];

/// Reads the register at `offset`. Not for `PKTHDR`, `PAYLOAD` and `RXFIFO`, whose access
/// changes the FIFOs: [`REGISTERS`] lists them for completeness.
pub fn read(offset: usize) -> u32 {
    mmio::read(soc::DSIM1_BASE + offset)
}

fn write(offset: usize, value: u32) {
    mmio::write(soc::DSIM1_BASE + offset, value)
}

fn modify(offset: usize, clear: u32, set: u32) {
    mmio::modify(soc::DSIM1_BASE + offset, clear, set)
}

/// Whether reading the register at `offset` has no side effect.
pub fn is_plain(offset: usize) -> bool {
    !matches!(offset, 0x34 | 0x38 | 0x3C)
}

/// `MDRESOL`: the main display's resolution, (width, height). `s5p_mipi_dsi_lowlevel.c`
/// `s5p_mipi_dsi_set_main_disp_resol`: width in bits 0-10, height in bits 16-26, bit 31
/// `MAIN_STAND_BY`.
pub fn resolution() -> (u32, u32) {
    let value = read(MDRESOL);
    (value & 0x7FF, (value >> 16) & 0x7FF)
}

// STATUS
const STOP_STATE_DAT: u32 = 0xF;
const STOP_STATE_CLK: u32 = 1 << 8;
const TX_READY_HS_CLK: u32 = 1 << 10;
const PLL_STABLE: u32 = 1 << 31;
// CLKCTRL
const LANE_ESC_CLKEN_SHIFT: u32 = 19;
const BYTE_CLKEN: u32 = 1 << 24;
const BYTE_CLK_SRC_MASK: u32 = 3 << 25;
const PLL_BYPASS: u32 = 1 << 27;
const ESC_CLKEN: u32 = 1 << 28;
const TX_REQUEST_HSCLK: u32 = 1 << 31;
// ESCMODE
const TX_LPDT_LP: u32 = 1 << 6;
const CMD_LPDT_LP: u32 = 1 << 7;
const STOP_STATE_CNT_SHIFT: u32 = 21;
// PLLCTRL
const PLL_EN: u32 = 1 << 23;
// INTSRC
const SFR_PL_FIFO_EMPTY: u32 = 1 << 29;
const RX_DAT_DONE: u32 = 1 << 18;
// FIFOCTRL
const SFR_HEADER_EMPTY: u32 = 1 << 22;
/// What `RXFIFO` reads once the receive FIFO is drained (`DSIM_RX_FIFO_READ_DONE`).
const RX_FIFO_READ_DONE: u32 = 0x3080_0002;
/// Receive FIFO depth in words (`DSIM_MAX_RX_FIFO`).
const RX_FIFO_WORDS: usize = 64;
const RXFIFO: usize = 0x3C;

/// The four data lanes and the clock lane (`DSIM_LANE_CLOCK` bit 0, `DATA0`-`3` bits 1-4).
const LANES: u32 = 0x1F;

/// `S5P_MIPI_DPHY_CONTROL(1)` on the 5410: PMU + 0x714 + 4 (`mach-exynos/include/mach/
/// regs-pmu.h:43`), `ENABLE` bit 0, `MRESETN` bit 2 (`plat-s5p/setup-mipiphy.c`).
const PMU_MIPI_DPHY1_CONTROL: usize = soc::PMU_BASE + 0x718;

/// Video timing of the DSI link: the board file's `dsim_lcd_info`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VideoTiming {
    /// Active pixels per line, lines.
    pub width: u32,
    #[allow(missing_docs)]
    pub height: u32,
    /// Horizontal front porch, back porch, sync width, in pixels.
    pub hfp: u32,
    #[allow(missing_docs)]
    pub hbp: u32,
    #[allow(missing_docs)]
    pub hsa: u32,
    /// Vertical back porch, sync width, "stable VFP", command-allowed lines.
    pub vbp: u32,
    #[allow(missing_docs)]
    pub vsa: u32,
    #[allow(missing_docs)]
    pub stable_vfp: u32,
    #[allow(missing_docs)]
    pub cmd_allow: u32,
}

/// The GT-I9500's panel: `dsim_lcd_info` for `CONFIG_LCD_MIPI_S6E8FA0`. `HFP_DSIM` is
/// `40 * 109.5 / 133`, 32 in integer arithmetic.
pub const GT_I9500_TIMING: VideoTiming = VideoTiming {
    width: 1080,
    height: 1920,
    hfp: 32,
    hbp: 16,
    hsa: 10,
    vbp: 3,
    vsa: 1,
    stable_vfp: 1,
    cmd_allow: 6,
};

/// D-PHY PLL settings: `Fout = 24 MHz * M / P / 2^S`, the lanes' bit clock is twice that.
const PLL_P: u32 = 3;
const PLL_M: u32 = 56;
const PLL_S: u32 = 0;
/// `pll_stable_time` of the board file.
const PLL_STABLE_TIME: u32 = 100_000;
/// Escape clock the board file asks for.
const ESC_CLOCK_HZ: u32 = 8_000_000;
/// Stop-state holding count, BTA timeout and LP receive timeout (`dsim_info`).
const STOP_HOLDING_COUNT: u32 = 0x10;
const BTA_TIMEOUT: u32 = 0xFF;
const RX_TIMEOUT: u32 = 0xFFFF;

/// A failed step of the bring-up or of a write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The D-PHY PLL did not report stable (`STATUS`).
    PllUnstable(u32),
    /// The lanes did not reach the stop state (`STATUS`).
    NotStopState(u32),
    /// A command did not leave the FIFO (`FIFOCTRL`, `INTSRC`).
    WriteTimeout(u32, u32),
    /// A long packet over the 16-bit length field.
    TooLong,
    /// A read got no answer (`INTSRC`).
    ReadTimeout(u32),
    /// The panel answered a read with an acknowledge-and-error report (the `RXFIFO` word).
    ReadError(u32),
    /// No usable answer in the receive FIFO (the last `RXFIFO` word).
    ReadBadAnswer(u32),
}

/// The values [`Dsim::init`] programs, worked out without touching the hardware, for comparing
/// with what the bootloader left.
pub fn planned_registers(timing: &VideoTiming) -> [(&'static str, u32); 8] {
    [
        ("CONFIG", config_value()),
        ("CLKCTRL", clkctrl_value()),
        ("TIMEOUT", (BTA_TIMEOUT << 16) | RX_TIMEOUT),
        (
            "PLLCTRL",
            PLL_EN | (PLL_P << 13) | (PLL_M << 4) | (PLL_S << 1),
        ),
        ("MDRESOL", (1 << 31) | (timing.height << 16) | timing.width),
        (
            "MVPORCH",
            (timing.cmd_allow << 28) | (timing.stable_vfp << 16) | timing.vbp,
        ),
        ("MHPORCH", (timing.hfp << 16) | timing.hbp),
        ("MSYNC", (timing.vsa << 22) | timing.hsa),
    ]
}

/// `CONFIG` after `s5p_mipi_dsi_init_config`, `_enable_lane` and `_display_config`: EOT packets
/// off (bit 28), HFP disabled in burst (bit 22), video mode (bit 25), burst (bits 26-27 = 1),
/// 24-bit (bits 12-14 = 7), 4 data lanes (bits 5-6 = 3), all lanes on.
const fn config_value() -> u32 {
    (1 << 28) | (1 << 26) | (1 << 25) | (1 << 22) | (7 << 12) | (3 << 5) | LANES
}

/// Byte clock: the PLL output over 8.
const fn byte_clock_hz() -> u32 {
    soc::FIN_HZ / PLL_P * PLL_M / (1 << PLL_S) / 8
}

/// The escape clock divider, as `s5p_mipi_dsi_set_clock` works it out on the 5410.
const fn escape_divider() -> u32 {
    let byte = byte_clock_hz();
    let mut div = byte / ESC_CLOCK_HZ;
    if byte / div >= 10_000_000 || byte / div > ESC_CLOCK_HZ {
        div += 1;
    }
    div
}

const fn clkctrl_value() -> u32 {
    TX_REQUEST_HSCLK | ESC_CLKEN | BYTE_CLKEN | (LANES << LANE_ESC_CLKEN_SHIFT) | escape_divider()
}

/// The DSI master.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Dsim;

impl Dsim {
    /// DSIM1.
    pub const fn new() -> Self {
        Self
    }

    /// Brings the controller up from scratch, in the vendor kernel's order, up to the point
    /// where the panel can be reset and sent commands: D-PHY on, software reset, FIFOs,
    /// configuration, lanes, PLL and clocks, stop state, timeouts, display timing, high-speed
    /// clock. `reset_panel` runs where the kernel resets the panel (`lcd_pd->reset`), after
    /// the link is up and before the display mode is set.
    pub fn init(&self, timing: &VideoTiming, reset_panel: impl FnOnce()) -> Result<(), Error> {
        let mct = Mct::new();

        // s5p_mipi_dsi_init_dsim
        mmio::modify(PMU_MIPI_DPHY1_CONTROL, 0, (1 << 2) | 1);
        write(SWRST, read(SWRST) | 1);
        mct.delay_us(10);
        modify(PLLCTRL, 3 << 24, 0);

        // s5p_mipi_dsi_init_link
        write(SWRST, read(SWRST) | 1);
        mct.delay_us(10);
        let fifo = read(FIFOCTRL);
        write(FIFOCTRL, fifo & !0x1F);
        mct.delay_ms(10);
        write(FIFOCTRL, fifo | 0x1F);
        write(CONFIG, (1 << 28) | (1 << 22) | (3 << 5));
        modify(CONFIG, 0, LANES);

        // s5p_mipi_dsi_set_clock
        modify(CLKCTRL, BYTE_CLK_SRC_MASK, 0);
        modify(
            PLLCTRL,
            0x7FFFF << 1,
            (PLL_P << 13) | (PLL_M << 4) | (PLL_S << 1),
        );
        modify(PLLCTRL, (0xF << 28) | (0x7 << 20), 0);
        write(PLLTMR, PLL_STABLE_TIME);
        write(PHYCTRL, 0x0AF);
        write(PHYTIMING, (0x06 << 8) | 0x0B);
        write(PHYTIMING1, (0x07 << 24) | (0x27 << 16) | (0x0D << 8) | 0x08);
        write(PHYTIMING2, (0x09 << 16) | (0x0D << 8) | 0x0B);
        modify(CLKCTRL, PLL_BYPASS, 0);
        write(INTSRC, 1 << 31);
        modify(PLLCTRL, 0, PLL_EN);
        let mut stable = false;
        for _ in 0..100 {
            mct.delay_ms(1);
            if read(STATUS) & PLL_STABLE != 0 {
                stable = true;
                break;
            }
        }
        if !stable {
            return Err(Error::PllUnstable(read(STATUS)));
        }
        modify(CLKCTRL, 0, BYTE_CLKEN);
        modify(CLKCTRL, ESC_CLKEN | 0xFFFF, ESC_CLKEN | escape_divider());
        modify(CLKCTRL, 0, LANES << LANE_ESC_CLKEN_SHIFT);

        let begin = mct.micros();
        loop {
            let status = read(STATUS);
            if status & STOP_STATE_DAT != 0 && status & (STOP_STATE_CLK | TX_READY_HS_CLK) != 0 {
                break;
            }
            if mct.micros() - begin > 10_000 {
                return Err(Error::NotStopState(status));
            }
        }
        modify(
            ESCMODE,
            0x7FF << STOP_STATE_CNT_SHIFT,
            STOP_HOLDING_COUNT << STOP_STATE_CNT_SHIFT,
        );
        modify(TIMEOUT, 0xFF << 16, BTA_TIMEOUT << 16);
        modify(TIMEOUT, 0xFFFF, RX_TIMEOUT);

        // The panel must come out of reset with the clock lane in LP-11, as in the kernel's
        // order, where the HS clock is requested only afterwards. The software reset does not
        // clear CLKCTRL, so a bootloader's TX_REQUEST_HSCLK survives the read-modify-writes
        // above. Measured: a reset with the HS clock running leaves the panel answering with
        // SoT errors after sleep out, and dark.
        modify(CLKCTRL, TX_REQUEST_HSCLK, 0);
        mct.delay_ms(1);
        reset_panel();

        // s5p_mipi_dsi_set_data_transfer_mode(0): commands in high speed
        modify(ESCMODE, CMD_LPDT_LP, 0);
        // s5p_mipi_dsi_set_display_mode
        modify(
            MVPORCH,
            0xFFFF_FFFF,
            (timing.cmd_allow << 28) | (timing.stable_vfp << 16) | timing.vbp,
        );
        modify(MHPORCH, 0xFFFF_FFFF, (timing.hfp << 16) | timing.hbp);
        modify(
            MSYNC,
            (0x3FF << 22) | 0xFFFF,
            (timing.vsa << 22) | timing.hsa,
        );
        modify(MDRESOL, 1 << 31, 0);
        modify(
            MDRESOL,
            (0x7FF << 16) | 0x7FF,
            (timing.height << 16) | timing.width,
        );
        modify(MDRESOL, 0, 1 << 31);
        modify(
            CONFIG,
            (3 << 26) | (1 << 25) | (3 << 18) | (7 << 12) | (3 << 16) | (7 << 8),
            (1 << 26) | (1 << 25) | (7 << 12),
        );
        // s5p_mipi_dsi_set_hs_enable
        modify(ESCMODE, TX_LPDT_LP | CMD_LPDT_LP, 0);
        modify(CLKCTRL, 0, TX_REQUEST_HSCLK);

        write(INTSRC, 0xFFFF_FFFF);
        modify(INTMSK, SFR_PL_FIFO_EMPTY | RX_DAT_DONE, 0);
        Ok(())
    }

    /// Requests the continuous high-speed clock on the clock lane (`CLKCTRL.TX_REQUEST_HSCLK`),
    /// or lets the lane go back to LP-11, waiting 1 ms.
    pub fn set_hs_clock(&self, on: bool) {
        modify(
            CLKCTRL,
            TX_REQUEST_HSCLK,
            if on { TX_REQUEST_HSCLK } else { 0 },
        );
        Mct::new().delay_ms(1);
    }

    /// Sends commands in low-power mode (`ESCMODE.CMD_LPDT`) or high speed.
    pub fn set_command_lp(&self, lp: bool) {
        modify(ESCMODE, CMD_LPDT_LP, if lp { CMD_LPDT_LP } else { 0 });
    }

    /// Decodes the error bits of an acknowledge-and-error report word (bits 8-23 of the
    /// `RXFIFO` word; the DSI specification's order).
    pub fn error_names(word: u32) -> impl Iterator<Item = &'static str> {
        const NAMES: [&str; 16] = [
            "SoT",
            "SoT sync",
            "EoT sync",
            "escape entry",
            "LP transmit sync",
            "HS receive timeout",
            "false control",
            "contention",
            "ECC single",
            "ECC multi",
            "checksum",
            "unknown type",
            "invalid VC",
            "invalid length",
            "reserved",
            "protocol violation",
        ];
        let bits = (word >> 8) & 0xFFFF;
        (0..16)
            .filter(move |b| bits >> b & 1 != 0)
            .map(|b| NAMES[b])
    }

    fn wait_header_fifo(&self) -> Result<(), Error> {
        let mct = Mct::new();
        let begin = mct.micros();
        while read(FIFOCTRL) & SFR_HEADER_EMPTY == 0 {
            if mct.micros() - begin > 20_000 {
                return Err(Error::WriteTimeout(read(FIFOCTRL), read(INTSRC)));
            }
        }
        Ok(())
    }

    /// Whether video frames pass: clears `INTSRC.FRAME_DONE` (bit 24) and reports whether it
    /// is set again after `wait_us`, and in how many of `samples` reads of `STATUS` the data
    /// lanes were all in the stop state (idle).
    pub fn link_activity(&self, wait_us: u64, samples: u32) -> (bool, u32) {
        write(INTSRC, 1 << 24);
        Mct::new().delay_us(wait_us);
        let frame_done = read(INTSRC) & (1 << 24) != 0;
        let idle = (0..samples)
            .filter(|_| read(STATUS) & STOP_STATE_DAT == STOP_STATE_DAT)
            .count() as u32;
        (frame_done, idle)
    }

    /// Sends a DCS write: `bytes[0]` the command, the rest its parameters. As the panel driver
    /// does (`s6e8fa0_write`): one byte a short write without parameter (type 0x05), two a
    /// short write with one (0x15), more a long write (0x39).
    pub fn dcs_write(&self, bytes: &[u8]) -> Result<(), Error> {
        match bytes.len() {
            0 => Ok(()),
            1 => {
                write(PKTHDR, (u32::from(bytes[0]) << 8) | 0x05);
                self.wait_header_fifo()
            }
            2 => {
                write(
                    PKTHDR,
                    (u32::from(bytes[1]) << 16) | (u32::from(bytes[0]) << 8) | 0x15,
                );
                self.wait_header_fifo()
            }
            len => {
                if len > 0xFFFF {
                    return Err(Error::TooLong);
                }
                write(INTSRC, SFR_PL_FIFO_EMPTY);
                for chunk in bytes.chunks(4) {
                    let mut word = 0u32;
                    for (i, &b) in chunk.iter().enumerate() {
                        word |= u32::from(b) << (8 * i);
                    }
                    write(PAYLOAD, word);
                }
                write(
                    PKTHDR,
                    ((len as u32 >> 8) << 16) | ((len as u32 & 0xFF) << 8) | 0x39,
                );
                let mct = Mct::new();
                let begin = mct.micros();
                while read(INTSRC) & SFR_PL_FIFO_EMPTY == 0 {
                    if mct.micros() - begin > 20_000 {
                        return Err(Error::WriteTimeout(read(FIFOCTRL), read(INTSRC)));
                    }
                }
                self.wait_header_fifo()
            }
        }
    }

    fn short_packet(&self, data_type: u8, b0: u8, b1: u8) -> Result<(), Error> {
        write(
            PKTHDR,
            (u32::from(b1) << 16) | (u32::from(b0) << 8) | u32::from(data_type),
        );
        self.wait_header_fifo()
    }

    fn drain_rx(&self) {
        for _ in 0..RX_FIFO_WORDS {
            if read(RXFIFO) == RX_FIFO_READ_DONE {
                break;
            }
        }
    }

    /// Reads `buffer.len()` bytes of the panel's register `register`, as `s5p_mipi_dsi_rd_data`
    /// with the panel driver's packet types (`s6e8fa0_read`): set the maximum return size
    /// (0x37), then a generic read with one parameter (0x14) for one byte, two-parameter
    /// (0x24) for two, a DCS read (0x06) for more. Returns the number of bytes received.
    pub fn dcs_read(&self, register: u8, buffer: &mut [u8]) -> Result<usize, Error> {
        let request = match buffer.len() {
            0 => return Ok(0),
            1 => 0x14,
            2 => 0x24,
            _ => 0x06,
        };
        self.read_request(request, register, buffer)
    }

    /// [`dcs_read`](Self::dcs_read) with a DCS read request (0x06) whatever the length: for
    /// the standard DCS registers, such as `0x0A` (power mode).
    pub fn dcs_read_standard(&self, register: u8, buffer: &mut [u8]) -> Result<usize, Error> {
        if buffer.is_empty() {
            return Ok(0);
        }
        self.read_request(0x06, register, buffer)
    }

    fn read_request(&self, request: u8, register: u8, buffer: &mut [u8]) -> Result<usize, Error> {
        let count = buffer.len().min(0xFF) as u8;
        self.drain_rx();
        self.short_packet(0x37, count, 0)?;
        write(INTSRC, RX_DAT_DONE);
        self.short_packet(request, register, 0)?;
        let mct = Mct::new();
        let begin = mct.micros();
        while read(INTSRC) & RX_DAT_DONE == 0 {
            if mct.micros() - begin > 50_000 {
                return Err(Error::ReadTimeout(read(INTSRC)));
            }
        }
        write(INTSRC, RX_DAT_DONE);

        let mut last = 0;
        for _ in 0..RX_FIFO_WORDS {
            let word = read(RXFIFO);
            last = word;
            let received = match word & 0xFF {
                0x02 => {
                    self.drain_rx();
                    return Err(Error::ReadError(word));
                }
                0x11 | 0x21 | 0x12 | 0x22 => {
                    let n = if matches!(word & 0xFF, 0x11 | 0x21) {
                        1
                    } else {
                        2
                    };
                    let n = n.min(buffer.len());
                    for (i, byte) in buffer.iter_mut().take(n).enumerate() {
                        *byte = (word >> (8 + 8 * i)) as u8;
                    }
                    n
                }
                0x1A | 0x1C => {
                    let size = ((word >> 8) & 0xFFFF) as usize;
                    let mut i = 0;
                    while i < size {
                        let data = read(RXFIFO);
                        for j in 0..4 {
                            if let Some(byte) = buffer.get_mut(i + j).filter(|_| i + j < size) {
                                *byte = (data >> (8 * j)) as u8;
                            }
                        }
                        i += 4;
                    }
                    size.min(buffer.len())
                }
                _ => continue,
            };
            self.drain_rx();
            return Ok(received);
        }
        Err(Error::ReadBadAnswer(last))
    }
}
