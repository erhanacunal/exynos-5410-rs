//! An I2C master on two GPIO pins (bit-banged), as the vendor kernel's `i2c-gpio`
//! (`drivers/i2c/busses/i2c-gpio.c`, `i2c-algo-bit.c`).
//!
//! Open drain is emulated as the kernel does without `sda_is_open_drain`: a line is released
//! (input, pulled up by the board) for high and driven low for low. The half clock period is
//! the kernel's default `udelay`, 5 µs (100 kHz). The clock line is read back after each
//! release, so a device may stretch it.

use crate::drivers::gpio::{Pin, Pull};
use crate::drivers::mct::Mct;

/// Half a clock period, µs (`i2c-gpio`'s default: 100 kHz).
const HALF_PERIOD_US: u64 = 5;
/// How long a device may hold the clock low, µs.
const STRETCH_TIMEOUT_US: u64 = 10_000;

/// Why a transfer failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The address was not acknowledged: no device there, or not powered.
    AddressNack,
    /// A data byte was not acknowledged; its index.
    DataNack(usize),
    /// The clock stayed low: a device holds it, or the bus has no pull-up.
    ClockStuck,
    /// The data line was low when the bus should have been idle.
    BusBusy,
    /// Nothing to transfer.
    Empty,
}

/// A bit-banged I2C bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2cGpio {
    scl: Pin,
    sda: Pin,
}

impl I2cGpio {
    /// The bus on `scl` and `sda`.
    pub const fn new(scl: Pin, sda: Pin) -> Self {
        Self { scl, sda }
    }

    /// The clock and data pins.
    pub fn pins(&self) -> (Pin, Pin) {
        (self.scl, self.sda)
    }

    /// Releases both lines (inputs, no pull: the board pulls them up), as `i2c-gpio` at probe.
    pub fn init(&self) {
        self.scl.set_input(Pull::None);
        self.sda.set_input(Pull::None);
    }

    fn delay(&self) {
        Mct::new().delay_us(HALF_PERIOD_US);
    }

    fn sda(&self, high: bool) {
        if high {
            self.sda.set_input(Pull::None)
        } else {
            self.sda.set_output(false)
        }
    }

    fn scl_low(&self) {
        self.scl.set_output(false);
    }

    fn scl_high(&self) -> Result<(), Error> {
        self.scl.set_input(Pull::None);
        let mct = Mct::new();
        let begin = mct.micros();
        while !self.scl.read() {
            if mct.micros() - begin > STRETCH_TIMEOUT_US {
                return Err(Error::ClockStuck);
            }
        }
        self.delay();
        Ok(())
    }

    /// START (or a repeated START): data falls while the clock is high.
    fn start(&self) -> Result<(), Error> {
        self.sda(true);
        self.delay();
        self.scl_high()?;
        if !self.sda.read() {
            return Err(Error::BusBusy);
        }
        self.sda(false);
        self.delay();
        self.scl_low();
        self.delay();
        Ok(())
    }

    /// STOP: data rises while the clock is high.
    fn stop(&self) {
        self.scl_low();
        self.sda(false);
        self.delay();
        let _ = self.scl_high();
        self.sda(true);
        self.delay();
    }

    /// Sends one byte; returns whether the device acknowledged it.
    fn write_byte(&self, byte: u8) -> Result<bool, Error> {
        for bit in (0..8).rev() {
            self.sda(byte & (1 << bit) != 0);
            self.delay();
            self.scl_high()?;
            self.scl_low();
        }
        self.sda(true);
        self.delay();
        self.scl_high()?;
        let ack = !self.sda.read();
        self.scl_low();
        self.delay();
        Ok(ack)
    }

    /// Receives one byte, then acknowledges it or not.
    fn read_byte(&self, ack: bool) -> Result<u8, Error> {
        let mut byte = 0u8;
        self.sda(true);
        for _ in 0..8 {
            self.delay();
            self.scl_high()?;
            byte = (byte << 1) | self.sda.read() as u8;
            self.scl_low();
        }
        self.sda(!ack);
        self.delay();
        self.scl_high()?;
        self.scl_low();
        self.sda(true);
        self.delay();
        Ok(byte)
    }

    fn send(&self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        self.start()?;
        if !self.write_byte(address << 1)? {
            return Err(Error::AddressNack);
        }
        for (i, &byte) in bytes.iter().enumerate() {
            if !self.write_byte(byte)? {
                return Err(Error::DataNack(i));
            }
        }
        Ok(())
    }

    fn receive(&self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        self.start()?;
        if !self.write_byte((address << 1) | 1)? {
            return Err(Error::AddressNack);
        }
        let last = buffer.len() - 1;
        for (i, byte) in buffer.iter_mut().enumerate() {
            *byte = self.read_byte(i != last)?;
        }
        Ok(())
    }

    /// Writes `bytes` to the device at 7-bit `address`: START, address, the bytes, STOP.
    pub fn write(&self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        if bytes.is_empty() {
            return Err(Error::Empty);
        }
        let result = self.send(address, bytes);
        self.stop();
        result
    }

    /// Writes `bytes`, then reads `buffer.len()` bytes after a repeated START (an SMBus block
    /// read when `bytes` is the register), then STOP.
    pub fn write_read(&self, address: u8, bytes: &[u8], buffer: &mut [u8]) -> Result<(), Error> {
        if bytes.is_empty() || buffer.is_empty() {
            return Err(Error::Empty);
        }
        let result = self
            .send(address, bytes)
            .and_then(|()| self.receive(address, buffer));
        self.stop();
        result
    }
}
