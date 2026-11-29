//! The Maxim MAX77803: the charger, the MUIC (the micro-USB port's switch, which routes UART2
//! to the jig), the flash LED and the haptic (vibration motor) driver, in one chip.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-mfd.c` (`i2c_devs17_emul`,
//! `gpio_i2c_data17`), `drivers/mfd/max77803.c`, `include/linux/mfd/max77803-private.h`.
//! It is on a bit-banged bus (`i2c-gpio` bus 17), clock GPK2(0) and data GPK2(1), and answers
//! at three addresses: [`PMIC_ADDRESS`] (charger, flash LED, the "top" registers),
//! [`MUIC_ADDRESS`] and [`HAPTIC_ADDRESS`]. Its interrupt is GPX1(4) (`GPIO_IF_PMIC_IRQ`).
//!
//! Only the top and haptic registers are named here. The MUIC carries the console: nothing in
//! this crate writes it. The charger's registers are for reading (a wrong value changes how the
//! battery is charged).

use crate::drivers::gpio::{self, Pin};
use crate::drivers::i2c_gpio::{self, I2cGpio};

/// Clock (`GPIO_IF_PMIC_SCL`, GPK2(0)) and data (`GPIO_IF_PMIC_SDA`, GPK2(1)).
pub const BUS: I2cGpio = I2cGpio::new(gpio::GPK2.pin(0), gpio::GPK2.pin(1));
/// Interrupt (`GPIO_IF_PMIC_IRQ`, GPX1(4)).
pub const INTERRUPT: Pin = gpio::GPX1.pin(4);

/// Charger, flash LED and top registers (`I2C_ADDR_PMIC`, 0xCC >> 1).
pub const PMIC_ADDRESS: u8 = 0x66;
/// The MUIC (`I2C_ADDR_MUIC`, 0x4A >> 1). Never written by this crate.
pub const MUIC_ADDRESS: u8 = 0x25;
/// The haptic driver (`I2C_ADDR_HAPTIC`, 0x90 >> 1).
pub const HAPTIC_ADDRESS: u8 = 0x48;

/// `MAX77803_PMIC_REG_PMIC_ID1`.
pub const REG_PMIC_ID1: u8 = 0x20;
/// `MAX77803_PMIC_REG_PMIC_ID2`: revision in bits 0-2, version in bits 3-7.
pub const REG_PMIC_ID2: u8 = 0x21;
/// `MAX77803_PMIC_REG_MAINCTRL1`.
pub const REG_MAINCTRL1: u8 = 0x2A;
/// `MAX77803_PMIC_REG_LSCNFG`: bit 7 is set while the motor runs (`max77803_haptic_i2c`).
pub const REG_LSCNFG: u8 = 0x2B;

/// Haptic registers, at [`HAPTIC_ADDRESS`]: `MAX77803_HAPTIC_REG_STATUS` to `_REV`.
pub mod haptic {
    /// `STATUS`.
    pub const REG_STATUS: u8 = 0x00;
    /// `CONFIG1`.
    pub const REG_CONFIG1: u8 = 0x01;
    /// `CONFIG2`: motor type, enable, PWM source, divider.
    pub const REG_CONFIG2: u8 = 0x02;
    /// `REV`, the last one.
    pub const REG_REV: u8 = 0x10;
    /// Number of registers, `STATUS` to `REV`.
    pub const REGISTERS: usize = 0x11;

    /// `CONFIG2` bit 7: a linear resonant actuator (`MOTOR_LRA`), not an eccentric mass motor.
    pub const MOTOR_LRA: u8 = 1 << 7;
    /// `CONFIG2` bit 6: drive the motor (`MOTOR_EN`).
    pub const MOTOR_EN: u8 = 1 << 6;
    /// `CONFIG2` bit 5: the kernel's `EXT_PWM` is this bit clear, the drive following the PWM
    /// input; set, presumably the chip's own PWM (`CONFIG_PWM*`, unused by the kernel).
    pub const INTERNAL_PWM: u8 = 1 << 5;
    /// `CONFIG2` bits 0-1 = 2: `DIVIDER_128`.
    pub const DIVIDER_128: u8 = 1 << 1;
}

/// The chip, on [`BUS`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Max77803;

impl Max77803 {
    /// The GT-I9500's.
    pub const fn new() -> Self {
        Self
    }

    /// Releases the bus lines (`i2c-gpio` at probe). Leaves the MUIC as it is.
    pub fn init(&self) {
        BUS.init();
    }

    /// Reads register `reg` at `address`.
    pub fn read(&self, address: u8, reg: u8) -> Result<u8, i2c_gpio::Error> {
        let mut value = [0];
        BUS.write_read(address, &[reg], &mut value)?;
        Ok(value[0])
    }

    /// Reads `buffer.len()` consecutive registers from `reg` at `address`.
    pub fn read_many(&self, address: u8, reg: u8, buffer: &mut [u8]) -> Result<(), i2c_gpio::Error> {
        BUS.write_read(address, &[reg], buffer)
    }

    /// Writes register `reg` at `address`.
    pub fn write(&self, address: u8, reg: u8, value: u8) -> Result<(), i2c_gpio::Error> {
        BUS.write(address, &[reg, value])
    }

    /// Sets the bits of `mask` in register `reg` at `address` to those of `value`, keeping the
    /// others (`max77803_update_reg`). Returns the value written.
    pub fn update(&self, address: u8, reg: u8, value: u8, mask: u8) -> Result<u8, i2c_gpio::Error> {
        let old = self.read(address, reg)?;
        let new = (old & !mask) | (value & mask);
        self.write(address, reg, new)?;
        Ok(new)
    }
}
