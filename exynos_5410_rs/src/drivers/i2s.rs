//! I2S0 of the audio subsystem, as clock slave: the codec drives BCLK and LRCLK, I2S0 sends
//! 16-bit stereo frames the CPU puts in its transmit FIFO.
//!
//! From the vendor kernel: `sound/soc/samsung/i2s.c` and `i2s-regs.h` (the Exynos 5410 takes the
//! layout without `CONFIG_SOC_EXYNOS5420`), `adonisuniv_wm5102.c`
//! (`adonisuniv_wm5102_aif1_hw_params`: I2S, normal polarities, codec master; `OPCLK` from
//! `PCLK`), `mach-exynos/dev-audio.c` (`exynos5_cfg_i2s`: GPZ(0-6) on function 2).
//!
//! [`I2s::init_slave_tx`] is `i2s_set_fmt`, `i2s_set_sysclk` (`SAMSUNG_I2S_OPCLK`,
//! `MOD_OPCLK_PCLK`; CDCLK gated, as `i2s_disable` leaves it), `i2s_hw_params` (two channels,
//! 16 bits) and `config_setup` (BFS 32, RFS 256; no prescaler in slave mode) in one, with the
//! FIFO flushed; [`I2s::start_tx`] is `i2s_txctrl(on)` without the DMA request.
//!
//! One FIFO entry is one frame: the left channel in bits 0-15, the right in 16-31.
//!
//! The audio power domain must be on and its clocks set ([`audss`](crate::drivers::audss)).

use crate::drivers::gpio::{self, Pull};
use crate::drivers::mct::Mct;
use crate::{mmio, soc};

const I2SCON: usize = 0x0;
const I2SMOD: usize = 0x4;
const I2SFIC: usize = 0x8;
const I2STXD: usize = 0x10;

/// The core out of reset (`QUIRK_NEED_RSTCLR`, set for I2S0 in `dev-audio.c`; `i2s.c` writes
/// it at probe, 0 at remove). While it is clear, the FIFO's flags stay 0 and a write to
/// `I2STXD` holds the bus for good (measured).
const CON_RSTCLR: u32 = 1 << 31;
const CON_FTXURSTATUS: u32 = 1 << 17;
const CON_TXFIFO_EMPTY: u32 = 1 << 10;
const CON_TXFIFO_FULL: u32 = 1 << 8;
const CON_TXDMA_PAUSE: u32 = 1 << 6;
const CON_TXCH_PAUSE: u32 = 1 << 4;
const CON_TXDMA_ACTIVE: u32 = 1 << 2;
const CON_ACTIVE: u32 = 1 << 0;

const MOD_OPCLK_PCLK: u32 = 3 << 30;
const MOD_CDCLKCON: u32 = 1 << 12;
const MOD_SLAVE: u32 = 1 << 11;
/// `MOD_TXONLY` is 0 in bits 8-9; BLCP, BLC 16 bits, I2S format, left channel on LRCLK low,
/// RCLK 256 fs and BCLK 32 fs are all 0 too.
const MOD_TXONLY: u32 = 0;

/// `FIC_TXFLUSH`; the TX FIFO's count from bit 8 (`FIC_TXCOUNT` keeps 4 bits, the field may be
/// wider: 7 bits read, up to the flush bit).
const FIC_TXFLUSH: u32 = 1 << 15;
const FIC_TXCOUNT_SHIFT: u32 = 8;
const FIC_TXCOUNT_MASK: u32 = 0x7F;

/// One cycle of a sine, full scale, 48 points: 1 kHz at 48 kHz.
pub const SINE_48: [i16; 48] = [
    0, 4277, 8481, 12539, 16383, 19947, 23170, 25996, 28377, 30273, 31650, 32487, 32767, 32487, 31650, 30273, 28377,
    25996, 23170, 19947, 16383, 12539, 8481, 4277, 0, -4277, -8481, -12539, -16383, -19947, -23170, -25996, -28377,
    -30273, -31650, -32487, -32767, -32487, -31650, -30273, -28377, -25996, -23170, -19947, -16384, -12539, -8481,
    -4277,
];

/// The I2S controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2s {
    base: usize,
}

/// I2S0, the one wired to the codec's AIF1.
pub const I2S0: I2s = I2s { base: soc::I2S0_BASE };

/// One frame of two 16-bit samples.
pub const fn frame(left: i16, right: i16) -> u32 {
    (left as u16 as u32) | (right as u16 as u32) << 16
}

impl I2s {
    /// `I2SCON`, `I2SMOD` and `I2SFIC` as read.
    pub fn registers(&self) -> (u32, u32, u32) {
        (self.read(I2SCON), self.read(I2SMOD), self.read(I2SFIC))
    }

    /// GPZ(0-6) on I2S, the controller out of reset, stopped and set as clock slave
    /// transmitting 16-bit stereo I2S, the FIFO flushed.
    pub fn init_slave_tx(&self) {
        for n in 0..7 {
            let pin = gpio::GPZ.pin(n);
            pin.set_function(2, Pull::None);
        }
        self.write(I2SCON, CON_RSTCLR | CON_TXDMA_PAUSE | CON_TXCH_PAUSE);
        self.write(I2SMOD, MOD_OPCLK_PCLK | MOD_CDCLKCON | MOD_SLAVE | MOD_TXONLY);
        self.flush_tx();
    }

    /// `i2s_fifo(FIC_TXFLUSH)`: the flush bit set for a microsecond.
    pub fn flush_tx(&self) {
        let fic = self.read(I2SFIC);
        self.write(I2SFIC, fic | FIC_TXFLUSH);
        Mct::new().delay_us(1);
        self.write(I2SFIC, fic & !FIC_TXFLUSH);
    }

    /// Starts sending: what is in the FIFO goes out at the codec's frame rate.
    pub fn start_tx(&self) {
        let con = self.read(I2SCON) & !(CON_TXCH_PAUSE | CON_TXDMA_ACTIVE);
        self.write(I2SCON, con | CON_ACTIVE | CON_TXDMA_PAUSE);
    }

    /// Stops sending, the channel paused.
    pub fn stop_tx(&self) {
        let con = self.read(I2SCON) & !CON_ACTIVE;
        self.write(I2SCON, con | CON_TXCH_PAUSE);
    }

    /// Frames in the transmit FIFO.
    pub fn tx_level(&self) -> u32 {
        (self.read(I2SFIC) >> FIC_TXCOUNT_SHIFT) & FIC_TXCOUNT_MASK
    }

    /// Whether the transmit FIFO is full or empty.
    pub fn tx_full(&self) -> bool {
        self.read(I2SCON) & CON_TXFIFO_FULL != 0
    }

    /// See [`I2s::tx_full`].
    pub fn tx_empty(&self) -> bool {
        self.read(I2SCON) & CON_TXFIFO_EMPTY != 0
    }

    /// Adds `frame` to the FIFO if it has room; returns whether it did.
    pub fn try_write(&self, frame: u32) -> bool {
        if self.tx_full() {
            return false;
        }
        self.write(I2STXD, frame);
        true
    }

    /// Whether the FIFO ran dry since the last call, which clears the flag (`FTXURSTATUS`,
    /// cleared by writing 1).
    pub fn take_underrun(&self) -> bool {
        let con = self.read(I2SCON);
        if con & CON_FTXURSTATUS != 0 {
            self.write(I2SCON, con);
            true
        } else {
            false
        }
    }

    fn read(&self, offset: usize) -> u32 {
        mmio::read(self.base + offset)
    }

    fn write(&self, offset: usize, value: u32) {
        mmio::write(self.base + offset, value);
    }
}
