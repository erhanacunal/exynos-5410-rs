//! The Maxim MAX17048 fuel gauge: the battery's voltage and state of charge (its model of the
//! cell, from the voltage alone).
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-battery.c` (`gpio_i2c_data_fg`,
//! `i2c-gpio` bus 18: clock GPK1(4), data GPK1(5); alert GPX1(5), `GPIO_FUEL_ALERT`),
//! `drivers/battery/max17048_fuelgauge.c` and
//! `include/linux/battery/fuelgauge/max17048_fuelgauge.h`. Address 0x36.
//!
//! Registers are 16 bits, most significant byte first on the bus (the kernel's SMBus word reads
//! come back swapped and it swaps them again). Read only here: the kernel writes `RCOMP` (a
//! temperature compensation and the alert threshold), and `MODE` for a reset; neither is needed
//! to read the gauge.
//!
//! - `VCELL`: bits 4-15 in 1.25 mV steps (`max17048_get_vcell`).
//! - `SOC`: with Samsung's battery model loaded (`is_using_model_data`), 1/512 % per bit
//!   (`max17048_get_soc`: × 0.001953125). Android then scales it (`sec_fg_get_scaled_capacity`,
//!   `capacity_max` 1000 minus a margin learnt at full charge): what it shows is a little above.

use crate::drivers::gpio::{self, Pin};
use crate::drivers::i2c_gpio::{self, I2cGpio};

/// Clock (`GPIO_FUEL_SCL_18V`, GPK1(4)) and data (`GPIO_FUEL_SDA_18V`, GPK1(5)).
pub const BUS: I2cGpio = I2cGpio::new(gpio::GPK1.pin(4), gpio::GPK1.pin(5));
/// Alert (`GPIO_FUEL_ALERT`, GPX1(5)): falls when the charge drops below the alert threshold.
pub const ALERT: Pin = gpio::GPX1.pin(5);
/// The gauge's 7-bit address (`SEC_FUELGAUGE_I2C_SLAVEADDR`).
pub const ADDRESS: u8 = 0x36;

/// `VCELL`.
pub const REG_VCELL: u8 = 0x02;
/// `SOC`.
pub const REG_SOC: u8 = 0x04;
/// `MODE`.
pub const REG_MODE: u8 = 0x06;
/// `VERSION`.
pub const REG_VERSION: u8 = 0x08;
/// `HIBRT`: hibernation thresholds.
pub const REG_HIBRT: u8 = 0x0A;
/// `CONFIG` (the kernel's `RCOMP`): compensation in the high byte, alert threshold and flags in
/// the low (bit 5 `ALRT`).
pub const REG_CONFIG: u8 = 0x0C;
/// `VALRT`: the voltage alert window.
pub const REG_VALRT: u8 = 0x14;
/// `CRATE`: the rate of change of the charge, 0.208 %/h per bit, signed.
pub const REG_CRATE: u8 = 0x16;
/// `VRESET/ID`.
pub const REG_VRESET_ID: u8 = 0x18;
/// `STATUS`.
pub const REG_STATUS: u8 = 0x1A;

/// One reading of the gauge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// `VCELL` as read.
    pub vcell: u16,
    /// `SOC` as read.
    pub soc: u16,
    /// `CRATE` as read.
    pub crate_: u16,
    /// `CONFIG` as read.
    pub config: u16,
    /// `STATUS` as read.
    pub status: u16,
}

impl Reading {
    /// The cell's voltage, mV.
    pub fn millivolts(&self) -> u32 {
        u32::from(self.vcell >> 4) * 1250 / 1000
    }

    /// The state of charge, in hundredths of a percent, as the kernel computes it with the
    /// battery model (1/512 % per bit).
    pub fn soc_centipercent(&self) -> u32 {
        (u64::from(self.soc) * 1_953_125 / 10_000_000) as u32
    }

    /// The rate of change of the charge, in thousandths of a percent per hour.
    pub fn crate_millipercent_per_hour(&self) -> i32 {
        i32::from(self.crate_ as i16) * 208
    }

    /// Whether the alert flag (`CONFIG` bit 5, `ALRT`) is set.
    pub fn alert(&self) -> bool {
        self.config & 0x20 != 0
    }
}

/// The gauge, on [`BUS`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Max17048;

impl Max17048 {
    /// The GT-I9500's.
    pub const fn new() -> Self {
        Self
    }

    /// Releases the bus lines (`i2c-gpio` at probe).
    pub fn init(&self) {
        BUS.init();
    }

    /// Reads the 16-bit register `reg`.
    pub fn read_word(&self, reg: u8) -> Result<u16, i2c_gpio::Error> {
        let mut data = [0u8; 2];
        BUS.write_read(ADDRESS, &[reg], &mut data)?;
        Ok(u16::from_be_bytes(data))
    }

    /// `VERSION`.
    pub fn version(&self) -> Result<u16, i2c_gpio::Error> {
        self.read_word(REG_VERSION)
    }

    /// Voltage, charge, rate, configuration and status.
    pub fn read(&self) -> Result<Reading, i2c_gpio::Error> {
        Ok(Reading {
            vcell: self.read_word(REG_VCELL)?,
            soc: self.read_word(REG_SOC)?,
            crate_: self.read_word(REG_CRATE)?,
            config: self.read_word(REG_CONFIG)?,
            status: self.read_word(REG_STATUS)?,
        })
    }

    /// The registers the kernel's `fg_read_regs` reads, `VCELL` to `STATUS` (0x02-0x1A), as
    /// words; index `(reg - 2) / 2`.
    pub fn registers(&self) -> Result<[u16; 13], i2c_gpio::Error> {
        let mut words = [0u16; 13];
        for (i, word) in words.iter_mut().enumerate() {
            *word = self.read_word(REG_VCELL + 2 * i as u8)?;
        }
        Ok(words)
    }
}
