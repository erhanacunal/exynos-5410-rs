//! HS-I2C, the Exynos 5 high-speed I2C master: polled transfers in "auto" mode.
//!
//! Follows the vendor kernel's `drivers/i2c/busses/i2c-exynos5.c` (`exynos5_i2c_xfer_msg`,
//! polling branch) and its register header `i2c-exynos5.h`. Each message is one auto-mode
//! transaction: the controller sends START, the address and the bytes from or into its FIFO,
//! and STOP if asked; without STOP the next message starts with a repeated START.
//!
//! Measured: the bootloader leaves HS-I2C1 unused, at its reset values, with its pins
//! GPA2(2-3) as GPIO outputs driven high (it drives the PMIC's bus by software, presumably). [`Hsi2c::init`] therefore does what `exynos5_i2c_init` does: pins (channel 1), clock
//! gate, master mode, and the timing computed from the measured `aclk_66`.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::drivers::gpio::{self, Pull};
use crate::drivers::mct::Mct;
use crate::{clock, mmio, soc};

const CTL: usize = 0x00;
const FIFO_CTL: usize = 0x04;
const TRAILING_CTL: usize = 0x08;
const INT_ENABLE: usize = 0x20;
const INT_STATUS: usize = 0x24;
const FIFO_STATUS: usize = 0x30;
const TX_DATA: usize = 0x34;
const RX_DATA: usize = 0x38;
const CONF: usize = 0x40;
const AUTO_CONF: usize = 0x44;
const TIMEOUT: usize = 0x48;
const TRANS_STATUS: usize = 0x50;
const TIMING_FS1: usize = 0x60;
const TIMING_FS2: usize = 0x64;
const TIMING_FS3: usize = 0x68;
const TIMING_SLA: usize = 0x6C;
const ADDR: usize = 0x70;

const CTL_FUNC_MODE_I2C: u32 = 1 << 0;
const CTL_MASTER: u32 = 1 << 3;
const CTL_RXCHON: u32 = 1 << 6;
const CTL_TXCHON: u32 = 1 << 7;
const CTL_SW_RESET: u32 = 1 << 31;
const FIFO_CTL_VALUE: u32 = (1 << 0) | (1 << 1) | (0x20 << 16) | (0x20 << 4);
const TRAILING_COUNT: u32 = 0xF;
const AUTO_READ: u32 = 1 << 16;
const AUTO_STOP: u32 = 1 << 17;
const AUTO_MASTER_RUN: u32 = 1 << 31;
const TIMEOUT_EN: u32 = 1 << 31;
/// `FIFO_STATUS` with both FIFOs empty (`HSI2C_FIFO_EMPTY`).
const FIFO_EMPTY: u32 = 0x0100_0100;
const RX_FIFO_EMPTY: u32 = 1 << 24;
/// `TRANS_STATUS` after a transaction without STOP: the bus held for a repeated START.
const TRANS_HELD: u32 = 0x2_0000;

/// `CLKGATE_IP_PERIC` (CMU + 0x10950): HS-I2C0-3 are bits 10-13 (`clock-exynos5410.c:2361`).
const CLKGATE_IP_PERIC: usize = soc::CMU_BASE + 0x1_0950;

/// How long one message may take, in microseconds, besides [`TIMEOUT_PER_BYTE_US`] for each
/// byte: the kernel's `nak_timeout` is a jiffy count of the same order.
const TIMEOUT_US: u64 = 20_000;
/// A byte takes 22.5 us at 400 kHz; long messages (the ES325's firmware goes in 1 KiB writes)
/// get this much more time a byte.
const TIMEOUT_PER_BYTE_US: u64 = 30;

/// Bus speed [`Hsi2c::reset`] sets up again when [`Hsi2c::init`] was never called.
pub const DEFAULT_SPEED_HZ: u32 = 400_000;

/// The speed each channel was last set up for, for [`Hsi2c::reset`].
static SPEED_HZ: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];

/// A failed transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The message did not finish in time: no device answered (NACK), or the bus is stuck.
    /// Holds `TRANS_STATUS` and `FIFO_STATUS`. The controller has been reset.
    Timeout {
        /// `TRANS_STATUS` when it gave up.
        trans_status: u32,
        /// `FIFO_STATUS` when it gave up.
        fifo_status: u32,
    },
    /// A message longer than the controller's 16-bit length field, or empty.
    Length,
}

/// One HS-I2C channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hsi2c {
    index: usize,
}

impl Hsi2c {
    /// Channel `index`, 0 to 3.
    ///
    /// # Panics
    ///
    /// If `index` is above 3.
    pub const fn new(index: usize) -> Self {
        assert!(index < soc::HSI2C_BASES.len());
        Self { index }
    }

    fn base(&self) -> usize {
        soc::HSI2C_BASES[self.index]
    }

    fn read_reg(&self, offset: usize) -> u32 {
        mmio::read(self.base() + offset)
    }

    fn write_reg(&self, offset: usize, value: u32) {
        mmio::write(self.base() + offset, value)
    }

    /// The registers worth printing, by name: `CTL` to `ADDR`, without the data FIFOs.
    pub fn registers(&self) -> [(&'static str, u32); 15] {
        [
            ("CTL", self.read_reg(CTL)),
            ("FIFO_CTL", self.read_reg(FIFO_CTL)),
            ("TRAILING", self.read_reg(TRAILING_CTL)),
            ("INT_EN", self.read_reg(INT_ENABLE)),
            ("INT_STAT", self.read_reg(INT_STATUS)),
            ("FIFO_STAT", self.read_reg(FIFO_STATUS)),
            ("CONF", self.read_reg(CONF)),
            ("AUTO_CONF", self.read_reg(AUTO_CONF)),
            ("TIMEOUT", self.read_reg(TIMEOUT)),
            ("TRANS_STAT", self.read_reg(TRANS_STATUS)),
            ("TIMING_FS1", self.read_reg(TIMING_FS1)),
            ("TIMING_FS2", self.read_reg(TIMING_FS2)),
            ("TIMING_FS3", self.read_reg(TIMING_FS3)),
            ("TIMING_SLA", self.read_reg(TIMING_SLA)),
            ("ADDR", self.read_reg(ADDR)),
        ]
    }

    /// Whether the channel's clock gate is open.
    pub fn clock_enabled(&self) -> bool {
        mmio::read(CLKGATE_IP_PERIC) & (1 << (10 + self.index)) != 0
    }

    /// Sets the pins (channel 0: GPA2(0) and GPA2(1), the Audience ES325's bus; channel 1:
    /// GPA2(2) and GPA2(3), the PMIC's; function 3, pull-up, as `exynos5_hs_i2c0_cfg_gpio` and
    /// `exynos5_hs_i2c1_cfg_gpio` do on the 5410), opens the clock gate, makes the channel an
    /// I2C master and programs fast-mode timing for `speed` Hz from [`clock::aclk_66_hz`], as
    /// `exynos5_i2c_init` does. The vendor kernel runs both buses at 400 kHz.
    ///
    /// # Panics
    ///
    /// On channels 2 and 3, whose pins this crate does not know yet.
    pub fn init(&self, speed: u32) {
        let pins = match self.index {
            0 => [0, 1],
            1 => [2, 3],
            _ => panic!("only HS-I2C0's and HS-I2C1's pins are known"),
        };
        for n in pins {
            gpio::GPA2.pin(n).set_function(3, Pull::Up);
        }
        mmio::modify(CLKGATE_IP_PERIC, 0, 1 << (10 + self.index));
        self.write_reg(CTL, CTL_FUNC_MODE_I2C | CTL_MASTER);
        self.write_reg(TRAILING_CTL, TRAILING_COUNT);
        self.write_reg(INT_ENABLE, 0);
        self.set_speed(clock::aclk_66_hz(), speed);
        SPEED_HZ[self.index].store(speed, Ordering::Relaxed);
    }

    /// Programs the fast-mode timing for `speed` Hz from an input clock of `clock` Hz, with
    /// `exynos5_i2c_set_timing`'s arithmetic.
    pub fn set_speed(&self, clock: u32, speed: u32) {
        let filter = (self.read_reg(CONF) >> 16) & 0x7;
        let cycles = (clock / speed).saturating_sub(8 + 2 * filter);
        let mut div = 0;
        let mut sum = cycles;
        while div < 256 {
            sum = cycles / (div + 1);
            if sum < 128 {
                break;
            }
            div += 1;
        }
        let sum = sum.saturating_sub(2);
        let scl = sum / 2;
        self.write_reg(TIMING_FS1, (scl << 24) | (scl << 16) | (scl << 8));
        self.write_reg(TIMING_FS2, ((scl / 2) << 24) | (scl << 8) | scl);
        self.write_reg(TIMING_FS3, (div << 16) | sum);
        self.write_reg(TIMING_SLA, scl / 2);
    }

    /// Resets the controller (`CTL.SW_RESET`) and sets it up again, as `exynos5_i2c_reset`.
    pub fn reset(&self) {
        let ctl = self.read_reg(CTL);
        self.write_reg(CTL, ctl | CTL_SW_RESET);
        self.write_reg(CTL, ctl & !CTL_SW_RESET);
        let speed = SPEED_HZ[self.index].load(Ordering::Relaxed);
        self.init(if speed == 0 { DEFAULT_SPEED_HZ } else { speed });
    }

    /// Starts one auto-mode message of `len` bytes to or from `address`.
    fn begin(&self, address: u8, len: usize, read: bool, stop: bool) -> Result<(), Error> {
        if len == 0 || len > 0xFFFF {
            return Err(Error::Length);
        }
        self.write_reg(TIMEOUT, self.read_reg(TIMEOUT) & !TIMEOUT_EN);
        self.write_reg(FIFO_CTL, FIFO_CTL_VALUE);
        let mut ctl = self.read_reg(CTL) & !(CTL_RXCHON | CTL_TXCHON);
        ctl |= if read { CTL_RXCHON } else { CTL_TXCHON };
        let mut auto = self.read_reg(AUTO_CONF) & !(AUTO_READ | AUTO_STOP | 0xFFFF);
        if read {
            auto |= AUTO_READ;
        }
        if stop {
            auto |= AUTO_STOP;
        }
        let addr = self.read_reg(ADDR) & !((0x3FF << 10) | 0x3FF | (0xFF << 24));
        self.write_reg(ADDR, addr | (u32::from(address & 0x7F) << 10));
        self.write_reg(CTL, ctl);
        self.write_reg(AUTO_CONF, auto | len as u32);
        self.write_reg(AUTO_CONF, self.read_reg(AUTO_CONF) | AUTO_MASTER_RUN);
        Ok(())
    }

    fn fail(&self) -> Error {
        let error =
            Error::Timeout { trans_status: self.read_reg(TRANS_STATUS), fifo_status: self.read_reg(FIFO_STATUS) };
        self.reset();
        error
    }

    fn write_message(&self, address: u8, bytes: &[u8], stop: bool) -> Result<(), Error> {
        self.begin(address, bytes.len(), false, stop)?;
        let mct = Mct::new();
        let begin = mct.micros();
        let timeout = TIMEOUT_US + TIMEOUT_PER_BYTE_US * bytes.len() as u64;
        let mut sent = 0;
        while sent < bytes.len() {
            if mct.micros() - begin > timeout {
                return Err(self.fail());
            }
            if self.read_reg(FIFO_STATUS) & 0x7F < 64 {
                self.write_reg(TX_DATA, u32::from(bytes[sent]));
                sent += 1;
            }
        }
        loop {
            let fifo = self.read_reg(FIFO_STATUS);
            let trans = self.read_reg(TRANS_STATUS);
            if fifo == FIFO_EMPTY && (trans == 0 || (!stop && trans == TRANS_HELD)) {
                return Ok(());
            }
            if mct.micros() - begin > timeout {
                return Err(self.fail());
            }
        }
    }

    fn read_message(&self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        self.begin(address, buffer.len(), true, true)?;
        let mct = Mct::new();
        let begin = mct.micros();
        let timeout = TIMEOUT_US + TIMEOUT_PER_BYTE_US * buffer.len() as u64;
        let mut received = 0;
        while received < buffer.len() {
            if self.read_reg(FIFO_STATUS) & RX_FIFO_EMPTY == 0 {
                buffer[received] = self.read_reg(RX_DATA) as u8;
                received += 1;
            } else if mct.micros() - begin > timeout {
                return Err(self.fail());
            }
        }
        Ok(())
    }

    /// Writes `bytes` to the device at the 7-bit `address`, then STOP.
    pub fn write(&self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        self.write_message(address, bytes, true)
    }

    /// Reads `buffer.len()` bytes from the device at `address`, then STOP.
    pub fn read(&self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        self.read_message(address, buffer)
    }

    /// Writes `bytes`, then reads into `buffer` after a repeated START: a register read.
    pub fn write_read(&self, address: u8, bytes: &[u8], buffer: &mut [u8]) -> Result<(), Error> {
        self.write_message(address, bytes, false)?;
        self.read_message(address, buffer)
    }
}
