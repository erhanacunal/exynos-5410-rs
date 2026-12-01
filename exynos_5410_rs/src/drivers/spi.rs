//! The SPI controllers (Samsung "S3C64XX" SPI), polled, as the master of one device whose chip
//! select is a GPIO. Only channel 2 is named, the audio codec's bus ([`SPI2`]).
//!
//! From the vendor kernel: `drivers/spi/spi-s3c64xx.c` (registers, `s3c64xx_spi_hwinit`,
//! `s3c64xx_spi_config`, `enable_datapath`, `wait_for_xfer`, `flush_fifo`),
//! `mach-exynos/setup-spi.c` (channel 2: FIFO level mask 0x7F, so 64 bytes; RX level at bit
//! 15; the clock from the CMU, `clk_from_cmu`; pins GPB1(1), (3), (4) on function 5, drive
//! strength 2) and `mach-exynos/clock-exynos5410.c` (`dout_spi2`, `sclk_spi2`).
//!
//! # Clock
//!
//! `sclk_spi2` = source (`CLKSRC_PERIC1[27:24]`) / (`CLKDIV_PERIC2[3:0]` + 1) /
//! (`CLKDIV_PERIC2[15:8]` + 1); the controller halves it for the bus ("There is
//! half-multiplier before the SPI", `s3c64xx_spi_config`). [`Spi::init`] takes the crystal,
//! XXTI, 24 MHz, as source and divides it to `2 × bus clock`, so the result does not depend on
//! the PLLs. The kernel asks for 10 MHz on the codec's bus (`max_speed_hz`); from 24 MHz the
//! nearest at or below is 6 MHz.
//!
//! # Transfers
//!
//! Each [`Spi::transfer`] is full duplex and fits the FIFO: the bytes to send go in first, the
//! packet count is set to their number so the controller clocks exactly that many, and the
//! received bytes are read once all have arrived. As the kernel does for transfers that fit,
//! the FIFOs are flushed after each one (`flush_fifo`).

use crate::drivers::gpio::{self, Drive, Pin, Pull};
use crate::drivers::mct::Mct;
use crate::{mmio, soc};

const CH_CFG: usize = 0x00;
const MODE_CFG: usize = 0x08;
const SLAVE_SEL: usize = 0x0C;
const INT_EN: usize = 0x10;
const STATUS: usize = 0x14;
const TX_DATA: usize = 0x18;
const RX_DATA: usize = 0x1C;
const PACKET_CNT: usize = 0x20;
const PENDING_CLR: usize = 0x24;
const SWAP_CFG: usize = 0x28;
const FB_CLK: usize = 0x2C;

const CH_HS_EN: u32 = 1 << 6;
const CH_SW_RST: u32 = 1 << 5;
const CH_SLAVE: u32 = 1 << 4;
const CH_CPOL_L: u32 = 1 << 3;
const CH_CPHA_B: u32 = 1 << 2;
const CH_RXCH_ON: u32 = 1 << 1;
const CH_TXCH_ON: u32 = 1 << 0;

/// `MODE_CFG`: channel and bus transfer sizes (bits 29-30, 17-18; 0 is a byte), the trailing
/// count (bits 19-28), RX and TX DMA (bits 2, 1).
const MODE_TSZ_MASK: u32 = (3 << 29) | (3 << 17);
const MODE_TRAILCNT_MASK: u32 = 0x3FF << 19;
const MODE_DMA_MASK: u32 = (1 << 2) | (1 << 1);

const SLAVE_SIG_INACT: u32 = 1 << 0;
const PACKET_CNT_EN: u32 = 1 << 16;
/// All four error bits of `PENDING_CLR`: RX overrun, RX underrun, TX overrun, TX underrun.
const PENDING_ERRORS: u32 = 0x1E;
/// `STATUS`: TX FIFO level at bit 6, RX FIFO level at bit 15 (`rx_lvl_offset`), 7 bits each
/// (`fifo_lvl_mask`).
const STATUS_TX_LEVEL_SHIFT: u32 = 6;
const STATUS_RX_LEVEL_SHIFT: u32 = 15;
const STATUS_LEVEL_MASK: u32 = 0x7F;

/// `CLKSRC_PERIC1` (CMU + 0x10254), `CLKSRC_MASK_PERIC1` (+0x10354), `CLKDIV_PERIC2`
/// (+0x10560), `CLKGATE_IP_PERIC` (+0x10950): `regs-clock.h`.
const CLKSRC_PERIC1: usize = soc::CMU_BASE + 0x1_0254;
const CLKSRC_MASK_PERIC1: usize = soc::CMU_BASE + 0x1_0354;
const CLKDIV_PERIC2: usize = soc::CMU_BASE + 0x1_0560;
const CLKGATE_IP_PERIC: usize = soc::CMU_BASE + 0x1_0950;

/// Bytes in each FIFO: `(fifo_lvl_mask >> 1) + 1`.
pub const FIFO_BYTES: usize = 64;

/// Clock polarity and phase, as Linux's `SPI_MODE_n`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Clock idles low, data sampled on the rising edge.
    Mode0,
    /// Clock idles low, data sampled on the falling edge.
    Mode1,
    /// Clock idles high, data sampled on the falling edge.
    Mode2,
    /// Clock idles high, data sampled on the rising edge.
    Mode3,
}

/// Why a transfer failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// More than [`FIFO_BYTES`], or the two buffers differ in length.
    Length,
    /// Not all bytes came back in time; the RX FIFO level reached.
    Timeout(u32),
}

/// Where a channel's clock comes from: the bits of the CMU registers it uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ClockBits {
    /// Shift of its 4-bit source field in `CLKSRC_PERIC1`; its bit in `CLKSRC_MASK_PERIC1`.
    source_shift: u32,
    /// Shift of its 4-bit ratio and 8-bit pre-ratio in `CLKDIV_PERIC2`.
    ratio_shift: u32,
    pre_ratio_shift: u32,
    /// Its bit in `CLKGATE_IP_PERIC`.
    gate: u32,
}

/// One SPI channel, its pins and the chip select of its one device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Spi {
    base: usize,
    clock: ClockBits,
    /// Clock, MISO, MOSI.
    pins: [Pin; 3],
    pin_function: u32,
    chip_select: Pin,
}

/// Channel 2: clock GPB1(1), chip select GPB1(2) as a GPIO (`spi_audio_csi`), data GPB1(3)
/// and GPB1(4) (`s3c64xx_spi2_cfg_gpio`).
pub const SPI2: Spi = Spi {
    base: soc::SPI2_BASE,
    clock: ClockBits { source_shift: 24, ratio_shift: 0, pre_ratio_shift: 8, gate: 1 << 18 },
    pins: [gpio::GPB1.pin(1), gpio::GPB1.pin(3), gpio::GPB1.pin(4)],
    pin_function: 5,
    chip_select: gpio::GPB1.pin(2),
};

/// The registers of a channel and its clock, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registers {
    /// `CH_CFG`.
    pub ch_cfg: u32,
    /// `MODE_CFG`.
    pub mode_cfg: u32,
    /// `SLAVE_SEL`.
    pub slave_sel: u32,
    /// `STATUS`.
    pub status: u32,
    /// `SWAP_CFG`.
    pub swap_cfg: u32,
    /// `FB_CLK`.
    pub fb_clk: u32,
    /// Its source field in `CLKSRC_PERIC1` (0 and 1 are the crystal).
    pub clock_source: u32,
    /// Its ratio field in `CLKDIV_PERIC2`.
    pub clock_ratio: u32,
    /// Its pre-ratio field in `CLKDIV_PERIC2`.
    pub clock_pre_ratio: u32,
    /// Whether `CLKSRC_MASK_PERIC1` lets it through.
    pub clock_unmasked: bool,
    /// Whether `CLKGATE_IP_PERIC` lets the bus clock through.
    pub clock_gate_on: bool,
    /// The bus clock these give if the source is the crystal, else 0.
    pub bus_hz: u32,
    /// Functions of the clock, MISO, MOSI and chip select pins.
    pub pin_functions: [u32; 4],
}

impl Spi {
    /// Reads the channel's registers and clock settings, changing nothing.
    pub fn registers(&self) -> Registers {
        let source = (mmio::read(CLKSRC_PERIC1) >> self.clock.source_shift) & 0xF;
        let ratio = (mmio::read(CLKDIV_PERIC2) >> self.clock.ratio_shift) & 0xF;
        let pre_ratio = (mmio::read(CLKDIV_PERIC2) >> self.clock.pre_ratio_shift) & 0xFF;
        let bus_hz = if source <= 1 { soc::FIN_HZ / (ratio + 1) / (pre_ratio + 1) / 2 } else { 0 };
        Registers {
            ch_cfg: self.read(CH_CFG),
            mode_cfg: self.read(MODE_CFG),
            slave_sel: self.read(SLAVE_SEL),
            status: self.read(STATUS),
            swap_cfg: self.read(SWAP_CFG),
            fb_clk: self.read(FB_CLK),
            clock_source: source,
            clock_ratio: ratio,
            clock_pre_ratio: pre_ratio,
            clock_unmasked: mmio::read(CLKSRC_MASK_PERIC1) & (1 << self.clock.source_shift) != 0,
            clock_gate_on: mmio::read(CLKGATE_IP_PERIC) & self.clock.gate != 0,
            bus_hz,
            pin_functions: [
                self.pins[0].function(),
                self.pins[1].function(),
                self.pins[2].function(),
                self.chip_select.function(),
            ],
        }
    }

    /// Sets the channel up as master in `mode`, bytes, no DMA, no interrupts, its bus clock at
    /// most `max_hz` from the crystal; the chip select high (inactive). Returns the bus clock.
    ///
    /// # Panics
    ///
    /// If `max_hz` is under 24 MHz / 2 / 16 / 256.
    pub fn init(&self, mode: Mode, max_hz: u32) -> u32 {
        self.chip_select.set_output(true);
        for (i, pin) in self.pins.iter().enumerate() {
            // The kernel pulls the clock and the second data line up, the first down.
            pin.set_function(self.pin_function, if i == 1 { Pull::Down } else { Pull::Up });
            pin.set_drive(Drive::X2);
        }

        // The crystal through `ratio` and `pre_ratio`: the smallest total divider that is not
        // too fast, the pre-ratio taking what the 4-bit ratio cannot.
        let divider = (soc::FIN_HZ / 2).div_ceil(max_hz).max(1);
        assert!(divider <= 16 * 256, "SPI clock too slow");
        let (ratio, pre_ratio) = if divider <= 16 { (divider, 1) } else { (16, divider.div_ceil(16)) };
        let c = self.clock;
        mmio::modify(CLKGATE_IP_PERIC, 0, c.gate);
        mmio::modify(CLKSRC_MASK_PERIC1, 1 << c.source_shift, 0);
        mmio::modify(CLKSRC_PERIC1, 0xF << c.source_shift, 0);
        mmio::modify(
            CLKDIV_PERIC2,
            (0xF << c.ratio_shift) | (0xFF << c.pre_ratio_shift),
            ((ratio - 1) << c.ratio_shift) | ((pre_ratio - 1) << c.pre_ratio_shift),
        );
        mmio::modify(CLKSRC_MASK_PERIC1, 0, 1 << c.source_shift);

        // `s3c64xx_spi_hwinit`.
        self.write(SLAVE_SEL, SLAVE_SIG_INACT);
        self.write(INT_EN, 0);
        self.write(MODE_CFG, 0);
        self.write(PACKET_CNT, 0);
        self.write(PENDING_CLR, PENDING_ERRORS);
        self.write(PENDING_CLR, 0);
        self.write(SWAP_CFG, 0);
        self.write(MODE_CFG, MODE_TRAILCNT_MASK);
        self.flush();

        // `s3c64xx_spi_config`: polarity and phase, byte transfers.
        let (cpol, cpha) = match mode {
            Mode::Mode0 => (0, 0),
            Mode::Mode1 => (0, CH_CPHA_B),
            Mode::Mode2 => (CH_CPOL_L, 0),
            Mode::Mode3 => (CH_CPOL_L, CH_CPHA_B),
        };
        self.modify(CH_CFG, CH_SLAVE | CH_CPOL_L | CH_CPHA_B, cpol | cpha);
        self.modify(MODE_CFG, MODE_TSZ_MASK, 0);
        // The board's feedback delay (`fb_delay`).
        self.write(FB_CLK, 2);
        soc::FIN_HZ / ratio / pre_ratio / 2
    }

    /// Sends `tx` and receives as many bytes into `rx`, the chip select low throughout.
    pub fn transfer(&self, tx: &[u8], rx: &mut [u8]) -> Result<(), Error> {
        let len = tx.len();
        if len > FIFO_BYTES || rx.len() != len {
            return Err(Error::Length);
        }
        // `enable_datapath`, non-DMA: both channels on, the packet count bounding the clocks.
        self.modify(MODE_CFG, MODE_DMA_MASK, 0);
        self.write(PACKET_CNT, len as u32 | PACKET_CNT_EN);
        for &byte in tx {
            mmio::write8(self.base + TX_DATA, byte);
        }
        self.modify(CH_CFG, CH_HS_EN, CH_RXCH_ON | CH_TXCH_ON);
        self.chip_select.write(false);
        self.write(SLAVE_SEL, 0);

        // `wait_for_xfer`: the bus time plus 10 ms.
        let mct = Mct::new();
        let start = mct.micros();
        let result = loop {
            let level = (self.read(STATUS) >> STATUS_RX_LEVEL_SHIFT) & STATUS_LEVEL_MASK;
            if level as usize >= len {
                break Ok(());
            }
            if mct.micros() - start > 10_000 {
                break Err(Error::Timeout(level));
            }
        };

        self.write(SLAVE_SEL, SLAVE_SIG_INACT);
        if result.is_ok() {
            for byte in rx.iter_mut() {
                *byte = mmio::read8(self.base + RX_DATA);
            }
        }
        self.flush();
        self.chip_select.write(true);
        result
    }

    /// `flush_fifo`: channels off, a software reset while the FIFOs drain, DMA off.
    fn flush(&self) {
        self.write(PACKET_CNT, 0);
        self.modify(CH_CFG, CH_RXCH_ON | CH_TXCH_ON, 0);
        self.modify(CH_CFG, CH_HS_EN, CH_SW_RST);
        let mct = Mct::new();
        let start = mct.micros();
        while (self.read(STATUS) >> STATUS_TX_LEVEL_SHIFT) & STATUS_LEVEL_MASK != 0 && mct.micros() - start < 1000 {}
        let start = mct.micros();
        while (self.read(STATUS) >> STATUS_RX_LEVEL_SHIFT) & STATUS_LEVEL_MASK != 0 && mct.micros() - start < 1000 {
            let _ = mmio::read8(self.base + RX_DATA);
        }
        self.modify(CH_CFG, CH_SW_RST, 0);
        self.modify(MODE_CFG, MODE_DMA_MASK, 0);
    }

    fn read(&self, offset: usize) -> u32 {
        mmio::read(self.base + offset)
    }

    fn write(&self, offset: usize, value: u32) {
        mmio::write(self.base + offset, value);
    }

    fn modify(&self, offset: usize, clear: u32, set: u32) {
        mmio::modify(self.base + offset, clear, set);
    }
}
