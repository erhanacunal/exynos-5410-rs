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
const I2SRXD: usize = 0x14;
const I2SFICS: usize = 0x18;
const CON_RXFIFO_EMPTY: u32 = 1 << 9;
const CON_RXDMA_PAUSE: u32 = 1 << 5;
const CON_RXCH_PAUSE: u32 = 1 << 3;
/// `MOD_MASK`, bits 8-9: transmit only (0), receive only (1), both (2).
const MOD_MODE_MASK: u32 = 3 << 8;
const MOD_TXRX: u32 = 2 << 8;
const FIC_RXFLUSH: u32 = 1 << 7;
const I2SAHB: usize = 0x20;
const I2SSTR0: usize = 0x24;
const I2SSIZE: usize = 0x28;
const I2STRNCNT: usize = 0x2C;
const I2SLVL0ADDR: usize = 0x30;

/// The secondary FIFO's underrun (cleared by writing 1), DMA pause and request.
const CON_FTXSURSTAT: u32 = 1 << 24;
const CON_TXSDMA_PAUSE: u32 = 1 << 20;
const CON_TXSDMA_ACTIVE: u32 = 1 << 18;
/// The secondary FIFO fed by the IDMA.
const MOD_TXS_IDMA: u32 = 1 << 28;
/// `MOD_BLCS_MASK`: the secondary FIFO's sample size, 0 for 16 bits.
const MOD_BLCS_MASK: u32 = 3 << 26;

const AHB_INTENLVL0: u32 = 1 << 24;
const AHB_LVL0INT: u32 = 1 << 20;
const AHB_CLRLVL0INT: u32 = 1 << 16;
const AHB_DMARLD: u32 = 1 << 5;
const AHB_INTMASK: u32 = 1 << 3;
const AHB_DMAEN: u32 = 1 << 0;
/// `I2SSIZE_SHIFT`: the transfer's size in words in bits 16-31.
const SIZE_SHIFT: u32 = 16;
/// `I2STRNCNT` keeps 24 bits.
const TRNCNT_MASK: u32 = 0xFF_FFFF;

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

/// How much of the audio subsystem's RAM the IDMA may use: `idma.h` `MAX_IDMA_BUFFER`, 160 KiB.
pub const IDMA_RAM_SIZE: usize = 160 * 1024;

/// A ring buffer in the audio subsystem's RAM ([`soc::AUDSS_RAM_BASE`]) for the IDMA, one
/// 32-bit frame a word ([`frame`]). The RAM is Device memory: written a word at a time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IdmaBuffer {
    base: usize,
    frames: u32,
}

impl IdmaBuffer {
    /// `frames` frames from `offset` bytes into the RAM.
    ///
    /// # Panics
    ///
    /// If `frames` is 0 or above 65535 (`I2SSIZE` holds 16 bits), `offset` is not word-aligned
    /// or the buffer goes past [`IDMA_RAM_SIZE`].
    pub const fn new(offset: usize, frames: u32) -> Self {
        assert!(frames > 0 && frames <= 0xFFFF && offset % 4 == 0);
        assert!(offset + 4 * frames as usize <= IDMA_RAM_SIZE);
        Self { base: soc::AUDSS_RAM_BASE + offset, frames }
    }

    /// Its length in frames.
    pub const fn frames(&self) -> u32 {
        self.frames
    }

    /// Writes frame `index` (taken modulo the length).
    pub fn write(&self, index: u32, frame: u32) {
        mmio::write(self.base + 4 * (index % self.frames) as usize, frame);
    }

    /// Reads frame `index` (taken modulo the length).
    pub fn read(&self, index: u32) -> u32 {
        mmio::read(self.base + 4 * (index % self.frames) as usize)
    }
}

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

    /// Receiving on or off besides sending (`i2s_rxctrl` without the DMA request: `MOD_TXRX`,
    /// the receive channel unpaused), the receive FIFO flushed on the way.
    pub fn set_rx(&self, on: bool) {
        let fic = self.read(I2SFIC);
        self.write(I2SFIC, fic | FIC_RXFLUSH);
        Mct::new().delay_us(1);
        self.write(I2SFIC, fic & !FIC_RXFLUSH);
        let mode = self.read(I2SMOD) & !MOD_MODE_MASK;
        let con = self.read(I2SCON);
        if on {
            self.write(I2SMOD, mode | MOD_TXRX);
            self.write(I2SCON, (con & !CON_RXCH_PAUSE) | CON_RXDMA_PAUSE);
        } else {
            self.write(I2SMOD, mode | MOD_TXONLY);
            self.write(I2SCON, con | CON_RXCH_PAUSE | CON_RXDMA_PAUSE);
        }
    }

    /// A received frame if the receive FIFO has one.
    pub fn try_read(&self) -> Option<u32> {
        if self.read(I2SCON) & CON_RXFIFO_EMPTY != 0 { None } else { Some(self.read(I2SRXD)) }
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

    /// Starts the IDMA: it reads `frames` frames (one 32-bit word each) from `buffer`, in the
    /// audio subsystem's RAM, over and over (`AHB_DMARLD`) into the secondary FIFO, which goes
    /// out as the primary one does. [`I2s::init_slave_tx`] first.
    ///
    /// `idma_hw_params` (`MOD_TXS_IDMA`, `AHB_DMARLD`, `AHB_INTMASK`), `idma_enqueue` (start,
    /// size, the level address `level_frame` frames in, its interrupt enabled), `idma_control`
    /// (`AHB_DMAEN`) and `i2s_txctrl(on)` of the secondary DAI (`CON_TXSDMA_ACTIVE`). The level
    /// interrupt's status is followed with [`I2s::take_idma_level`]; it does not reach the GIC
    /// unless that is set up.
    ///
    pub fn start_idma(&self, buffer: &IdmaBuffer, level_frame: u32) {
        let frames = buffer.frames;
        self.write(I2SAHB, 0);
        let fics = self.read(I2SFICS);
        self.write(I2SFICS, fics | FIC_TXFLUSH);
        Mct::new().delay_us(1);
        self.write(I2SFICS, fics & !FIC_TXFLUSH);
        let mode = self.read(I2SMOD) & !MOD_BLCS_MASK;
        self.write(I2SMOD, mode | MOD_TXS_IDMA);
        self.write(I2SAHB, AHB_DMARLD | AHB_INTMASK);
        self.set_idma_level(buffer, level_frame);
        self.write(I2SSTR0, buffer.base as u32);
        self.write(I2SSIZE, frames << SIZE_SHIFT);
        self.write(I2SAHB, AHB_DMARLD | AHB_INTMASK | AHB_INTENLVL0 | AHB_DMAEN);
        let con = self.read(I2SCON) & !(CON_TXCH_PAUSE | CON_TXSDMA_PAUSE);
        self.write(I2SCON, con | CON_ACTIVE | CON_TXSDMA_ACTIVE);
    }

    /// Stops the IDMA and sending: `idma_control(STOP)`, `i2s_txctrl(off)`.
    pub fn stop_idma(&self) {
        let ahb = self.read(I2SAHB) & !(AHB_INTENLVL0 | AHB_DMAEN);
        self.write(I2SAHB, ahb);
        let con = self.read(I2SCON) & !(CON_TXSDMA_ACTIVE | CON_ACTIVE);
        self.write(I2SCON, con | CON_TXSDMA_PAUSE | CON_TXCH_PAUSE);
    }

    /// How many frames of the buffer the IDMA has taken since it last began it (`I2STRNCNT`,
    /// `idma_getpos`): the next frame it reads.
    pub fn idma_position(&self) -> u32 {
        self.read(I2STRNCNT) & TRNCNT_MASK
    }

    /// Whether the IDMA passed the level address since the last call, which clears the flag
    /// (`iis_irq`).
    pub fn take_idma_level(&self) -> bool {
        let ahb = self.read(I2SAHB);
        if ahb & AHB_LVL0INT != 0 {
            self.write(I2SAHB, ahb | AHB_CLRLVL0INT);
            true
        } else {
            false
        }
    }

    /// Moves the level address to `frame` frames into the buffer at `buffer` (`iis_irq` moves
    /// it one period on each time).
    pub fn set_idma_level(&self, buffer: &IdmaBuffer, frame: u32) {
        self.write(I2SLVL0ADDR, (buffer.base + 4 * (frame % buffer.frames) as usize) as u32);
    }

    /// Whether the secondary FIFO ran dry since the last call, which clears the flag.
    pub fn take_secondary_underrun(&self) -> bool {
        let con = self.read(I2SCON);
        if con & CON_FTXSURSTAT != 0 {
            self.write(I2SCON, con & !CON_FTXURSTATUS);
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
