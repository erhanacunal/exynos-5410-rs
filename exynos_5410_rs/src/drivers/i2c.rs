//! The Samsung I2C master (the "s3c2440-i2c" block, not HS-I2C), polled.
//!
//! Registers and the transfer sequence: the vendor kernel's `drivers/i2c/busses/i2c-s3c2410.c`
//! and `plat-samsung/include/plat/regs-iic.h`. Channels 0-7 are at `0x12C60000 + n * 0x10000`
//! (`EXYNOS5_PA_IIC`), clocked from `aclk_66` (PCLK), gated in `CLKGATE_IP_PERIC` bit `6 + n`
//! (`clock-exynos5410.c:2337`).
//!
//! On the GT-I9500, channel 0 is the touch screen's (`touch_i2c0_platdata`, 400 kHz, Synaptics
//! at 0x20; pins GPB3(0) SDA and GPB3(1) SCL, function 2, no pull:
//! `board-universal5410-input.c`, `gpio-exynos5410-3g-rev00.h:48`).
//!
//! A message: `IICSTAT` sets master transmit or receive and generates START; each byte ends
//! with the pending flag in `IICCON`, which must be cleared to go on; `IICSTAT` bit 0 is the
//! acknowledge of the last byte sent (0: ACK); clearing the ACK enable before the last byte
//! received sends NACK there; STOP is `IICSTAT` with bit 5 clear, then the pending flag
//! cleared.

use crate::drivers::gpio::{self, Pull};
use crate::drivers::mct::Mct;
use crate::{clock, mmio, soc};

/// `EXYNOS5_PA_IIC(0)`.
const BASE: usize = 0x12C6_0000;
/// `CLKGATE_IP_PERIC` (CMU + 0x10950).
const CLKGATE_IP_PERIC: usize = soc::CMU_BASE + 0x1_0950;

const IICCON: usize = 0x00;
const IICSTAT: usize = 0x04;
const IICDS: usize = 0x0C;
const IICLC: usize = 0x10;

const CON_ACKEN: u32 = 1 << 7;
/// Clock source PCLK / 512 instead of / 16.
const CON_TXDIV_512: u32 = 1 << 6;
/// The pending flag only works with the interrupt enabled (it is never routed here).
const CON_IRQEN: u32 = 1 << 5;
const CON_IRQPEND: u32 = 1 << 4;

const STAT_MASTER_RX: u32 = 2 << 6;
const STAT_MASTER_TX: u32 = 3 << 6;
const STAT_START: u32 = 1 << 5;
const STAT_TXRXEN: u32 = 1 << 4;
const STAT_ARBITR: u32 = 1 << 3;
const STAT_LASTBIT: u32 = 1 << 0;

/// `IICLC`: filter on, SDA output delay 5 clocks (`S3C2410_IICLC_SDA_DELAY5`), as the kernel's
/// `sda_delay = 100` ns gives at 66 MHz.
const LC_FILTER_DELAY5: u32 = (1 << 2) | 1;

/// One byte may take this long, in microseconds (a byte at 100 kHz is 90 µs).
const BYTE_TIMEOUT_US: u64 = 5_000;

/// Fastest standard bus speed.
pub const DEFAULT_SPEED_HZ: u32 = 400_000;

/// Why a transfer failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The address was not acknowledged: no device there, or not powered.
    AddressNack,
    /// A data byte was not acknowledged; its index.
    DataNack(usize),
    /// Lost arbitration: another master, or a stuck bus.
    Arbitration,
    /// A byte did not finish in time. Holds `IICSTAT`.
    Timeout(u32),
    /// Nothing to transfer.
    Empty,
}

/// One I2C channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2c {
    index: usize,
}

impl I2c {
    /// Channel `index`, 0 to 7.
    ///
    /// # Panics
    ///
    /// If `index` is out of range.
    pub const fn new(index: usize) -> Self {
        assert!(index < 8);
        Self { index }
    }

    fn base(&self) -> usize {
        BASE + self.index * 0x1_0000
    }

    fn read_reg(&self, offset: usize) -> u32 {
        mmio::read(self.base() + offset)
    }

    fn write_reg(&self, offset: usize, value: u32) {
        mmio::write(self.base() + offset, value);
    }

    /// `IICCON`, `IICSTAT`, `IICADD`, `IICDS`, `IICLC` as read.
    pub fn registers(&self) -> [(&'static str, u32); 5] {
        [
            ("IICCON", self.read_reg(IICCON)),
            ("IICSTAT", self.read_reg(IICSTAT)),
            ("IICADD", self.read_reg(0x08)),
            ("IICDS", self.read_reg(IICDS)),
            ("IICLC", self.read_reg(IICLC)),
        ]
    }

    /// Opens the clock gate, sets the pins (channel 0 only) and the bus speed: at most
    /// `speed` Hz, from PCLK (`aclk_66`) / 16 / (1 to 16) as the kernel's
    /// `s3c24xx_i2c_calcdivisor`.
    ///
    /// # Panics
    ///
    /// If the channel is not 0: the others' pins are not known here.
    pub fn init(&self, speed: u32) {
        assert!(self.index == 0, "only I2C0's pins are known");
        mmio::modify(CLKGATE_IP_PERIC, 0, 1 << (6 + self.index));
        for n in [0, 1] {
            gpio::GPB3.pin(n).set_function(2, Pull::None);
        }
        let pclk = clock::aclk_66_hz();
        let divider = (pclk / 16).div_ceil(speed.max(1)).clamp(1, 16);
        self.write_reg(IICSTAT, 0);
        self.write_reg(IICCON, CON_IRQEN | CON_ACKEN | (divider - 1));
        self.write_reg(IICLC, LC_FILTER_DELAY5);
    }

    /// The bus speed `init` set, in Hz.
    pub fn speed_hz(&self) -> u32 {
        let con = self.read_reg(IICCON);
        let pre = if con & CON_TXDIV_512 != 0 { 512 } else { 16 };
        clock::aclk_66_hz() / pre / ((con & 0xF) + 1)
    }

    fn wait_pending(&self) -> Result<(), Error> {
        let mct = Mct::new();
        let begin = mct.micros();
        while self.read_reg(IICCON) & CON_IRQPEND == 0 {
            if mct.micros() - begin > BYTE_TIMEOUT_US {
                return Err(Error::Timeout(self.read_reg(IICSTAT)));
            }
        }
        if self.read_reg(IICSTAT) & STAT_ARBITR != 0 {
            return Err(Error::Arbitration);
        }
        Ok(())
    }

    fn clear_pending(&self) {
        let con = self.read_reg(IICCON);
        self.write_reg(IICCON, con & !CON_IRQPEND);
    }

    /// Sets the ACK enable. A pending flag read as 1 is written back as 1, which leaves it.
    fn set_ack(&self, on: bool) {
        let con = self.read_reg(IICCON);
        self.write_reg(
            IICCON,
            if on {
                con | CON_ACKEN
            } else {
                con & !CON_ACKEN
            },
        );
    }

    fn stop(&self, mode: u32) {
        self.write_reg(IICSTAT, mode | STAT_TXRXEN);
        self.clear_pending();
        let mct = Mct::new();
        let begin = mct.micros();
        while self.read_reg(IICSTAT) & STAT_START != 0 && mct.micros() - begin < BYTE_TIMEOUT_US {}
        self.write_reg(IICSTAT, 0);
        self.set_ack(true);
    }

    fn start(&self, mode: u32, address_byte: u8) -> Result<(), Error> {
        self.set_ack(true);
        self.write_reg(IICSTAT, mode | STAT_TXRXEN);
        self.write_reg(IICDS, address_byte as u32);
        self.write_reg(IICSTAT, mode | STAT_TXRXEN | STAT_START);
        self.wait_pending()?;
        if self.read_reg(IICSTAT) & STAT_LASTBIT != 0 {
            return Err(Error::AddressNack);
        }
        Ok(())
    }

    /// Writes `bytes` to the device at 7-bit `address`: START, address, the bytes, STOP.
    pub fn write(&self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        if bytes.is_empty() {
            return Err(Error::Empty);
        }
        let result = (|| {
            self.start(STAT_MASTER_TX, address << 1)?;
            for (i, &byte) in bytes.iter().enumerate() {
                self.write_reg(IICDS, byte as u32);
                self.clear_pending();
                self.wait_pending()?;
                if self.read_reg(IICSTAT) & STAT_LASTBIT != 0 {
                    return Err(Error::DataNack(i));
                }
            }
            Ok(())
        })();
        self.stop(STAT_MASTER_TX);
        result
    }

    /// Reads `buffer.len()` bytes from the device at 7-bit `address`: START, address, the
    /// bytes (NACK on the last), STOP.
    pub fn read(&self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        if buffer.is_empty() {
            return Err(Error::Empty);
        }
        let result = (|| {
            self.start(STAT_MASTER_RX, (address << 1) | 1)?;
            let last = buffer.len() - 1;
            for (i, byte) in buffer.iter_mut().enumerate() {
                if i == last {
                    self.set_ack(false);
                }
                self.clear_pending();
                self.wait_pending()?;
                *byte = self.read_reg(IICDS) as u8;
            }
            Ok(())
        })();
        self.stop(STAT_MASTER_RX);
        result
    }

    /// [`write`](Self::write) of `bytes`, then [`read`](Self::read) into `buffer`, with a STOP
    /// between.
    pub fn write_read(&self, address: u8, bytes: &[u8], buffer: &mut [u8]) -> Result<(), Error> {
        self.write(address, bytes)?;
        self.read(address, buffer)
    }
}
