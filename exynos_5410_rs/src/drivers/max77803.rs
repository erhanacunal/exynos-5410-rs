//! The Maxim MAX77803: the charger, the MUIC (the micro-USB port's switch, which routes UART2
//! to the jig), the flash LED and the haptic (vibration motor) driver, in one chip.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-mfd.c` (`i2c_devs17_emul`,
//! `gpio_i2c_data17`), `drivers/mfd/max77803.c`, `include/linux/mfd/max77803-private.h`.
//! It is on a bit-banged bus (`i2c-gpio` bus 17), clock GPK2(0) and data GPK2(1), and answers
//! at three addresses: [`PMIC_ADDRESS`] (charger, flash LED, the "top" registers),
//! [`MUIC_ADDRESS`] and [`HAPTIC_ADDRESS`]. Its interrupt is GPX1(4) (`GPIO_IF_PMIC_IRQ`).
//!
//! Only the top, haptic and charger registers are named here. The MUIC carries the console:
//! nothing in this crate writes it. The charger's registers are only read ([`charger`],
//! [`Max77803::charger_status`]): a wrong value changes how the battery is charged.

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

/// Charger registers, at [`PMIC_ADDRESS`] (`max77803-private.h`; bits from
/// `include/linux/battery/charger/max77803_charger.h`, decoding from
/// `drivers/battery/max77803_charger.c`).
pub mod charger {
    /// `CHG_INT_OK`: the sources that are valid now.
    pub const REG_CHG_INT_OK: u8 = 0xB2;
    /// `CHG_DTLS_00`: input details.
    pub const REG_CHG_DTLS_00: u8 = 0xB3;
    /// `CHG_DTLS_01`: charger and battery details.
    pub const REG_CHG_DTLS_01: u8 = 0xB4;
    /// `CHG_DTLS_02`: bypass details.
    pub const REG_CHG_DTLS_02: u8 = 0xB5;
    /// `CHG_CNFG_00`: mode (bit 0 charger, 1 OTG, 2 buck, 3 boost).
    pub const REG_CHG_CNFG_00: u8 = 0xB7;
    /// `CHG_CNFG_02`: fast charge current, bits 0-5 in 33.3 mA steps.
    pub const REG_CHG_CNFG_02: u8 = 0xB9;
    /// `CHG_CNFG_04`: charge termination voltage, bits 0-4 (0x1D is 4.35 V).
    pub const REG_CHG_CNFG_04: u8 = 0xBB;
    /// `CHG_CNFG_09`: input current limit for the cable (`CHGIN`), 20 mA steps.
    pub const REG_CHG_CNFG_09: u8 = 0xC0;

    /// `CHG_INT_OK` bits.
    pub const BYP_OK: u8 = 0x01;
    /// See [`BYP_OK`].
    pub const BATP_OK: u8 = 0x04;
    /// See [`BYP_OK`].
    pub const BAT_OK: u8 = 0x08;
    /// See [`BYP_OK`].
    pub const CHG_OK: u8 = 0x10;
    /// See [`BYP_OK`]: the wireless input.
    pub const WCIN_OK: u8 = 0x20;
    /// See [`BYP_OK`]: the cable input.
    pub const CHGIN_OK: u8 = 0x40;
}

/// The cable input, `CHG_DTLS_00` bits 5-6 (`max77803_get_vbus_state`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vbus {
    /// Below the undervoltage lockout: nothing plugged in.
    BelowUvlo,
    /// Above the lockout but below the battery plus the input-to-system margin.
    BelowBattery,
    /// Above the overvoltage lockout.
    Overvoltage,
    /// Valid.
    Valid,
}

/// What the charger is doing, `CHG_DTLS_01` bits 0-3 (`max77803_get_charger_state`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChargeState {
    /// 0-2: precharge, fast charge in constant current or constant voltage.
    Charging(u8),
    /// 3-4: top-off, done.
    Full(u8),
    /// 5-7: timer fault, suspended by a thermistor or a temperature limit.
    NotCharging(u8),
    /// 8, 0xA, 0xB: off, or no valid input.
    Discharging(u8),
    /// Anything else.
    Unknown(u8),
}

/// The battery as the charger sees it, `CHG_DTLS_01` bits 4-6 (`max77803_get_health_state`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BatteryDetail {
    /// 0: no battery, the charger suspended.
    Missing,
    /// 1: present, below the precharge threshold.
    BelowPrecharge,
    /// 2: dead.
    Dead,
    /// 3: good.
    Good,
    /// 4: good but low.
    Low,
    /// 5: overvoltage.
    Overvoltage,
    /// Anything else.
    Unknown(u8),
}

/// The charger's registers, as read. Nothing is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChargerStatus {
    /// `CHG_INT_OK`.
    pub int_ok: u8,
    /// `CHG_DTLS_00` to `_02`.
    pub details: [u8; 3],
    /// `CHG_CNFG_00`.
    pub cnfg_00: u8,
    /// `CHG_CNFG_02`.
    pub cnfg_02: u8,
    /// `CHG_CNFG_04`.
    pub cnfg_04: u8,
    /// `CHG_CNFG_09`.
    pub cnfg_09: u8,
}

impl ChargerStatus {
    /// Whether a cable gives valid power (`CHGIN_OK`).
    pub fn cable(&self) -> bool {
        self.int_ok & charger::CHGIN_OK != 0
    }

    /// Whether a wireless charger does (`WCIN_OK`).
    pub fn wireless(&self) -> bool {
        self.int_ok & charger::WCIN_OK != 0
    }

    /// The cable input's state.
    pub fn vbus(&self) -> Vbus {
        match (self.details[0] >> 5) & 3 {
            0 => Vbus::BelowUvlo,
            1 => Vbus::BelowBattery,
            2 => Vbus::Overvoltage,
            _ => Vbus::Valid,
        }
    }

    /// What the charger is doing.
    pub fn state(&self) -> ChargeState {
        let d = self.details[1] & 0x0F;
        match d {
            0..=2 => ChargeState::Charging(d),
            3 | 4 => ChargeState::Full(d),
            5..=7 => ChargeState::NotCharging(d),
            8 | 0xA | 0xB => ChargeState::Discharging(d),
            _ => ChargeState::Unknown(d),
        }
    }

    /// The battery, as the charger sees it.
    pub fn battery(&self) -> BatteryDetail {
        match (self.details[1] >> 4) & 7 {
            0 => BatteryDetail::Missing,
            1 => BatteryDetail::BelowPrecharge,
            2 => BatteryDetail::Dead,
            3 => BatteryDetail::Good,
            4 => BatteryDetail::Low,
            5 => BatteryDetail::Overvoltage,
            d => BatteryDetail::Unknown(d),
        }
    }

    /// The fast charge current set, mA (`max77803_get_charge_current`).
    pub fn charge_current_ma(&self) -> u32 {
        u32::from(self.cnfg_02 & 0x3F) * 333 / 10
    }

    /// The input current limit set for the cable, mA (`max77803_get_input_current`).
    pub fn input_limit_ma(&self) -> u32 {
        u32::from(self.cnfg_09) * 20
    }

    /// Whether the termination voltage is 4.35 V (`CHG_PRM` 0x1D), as the kernel prints it;
    /// otherwise it reports 4.2 V.
    pub fn float_4v35(&self) -> bool {
        self.cnfg_04 & 0x1F == 0x1D
    }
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
    pub fn read_many(
        &self,
        address: u8,
        reg: u8,
        buffer: &mut [u8],
    ) -> Result<(), i2c_gpio::Error> {
        BUS.write_read(address, &[reg], buffer)
    }

    /// Writes register `reg` at `address`.
    pub fn write(&self, address: u8, reg: u8, value: u8) -> Result<(), i2c_gpio::Error> {
        BUS.write(address, &[reg, value])
    }

    /// Reads the charger's status and settings ([`ChargerStatus`]), writing nothing.
    pub fn charger_status(&self) -> Result<ChargerStatus, i2c_gpio::Error> {
        let mut details = [0u8; 3];
        self.read_many(PMIC_ADDRESS, charger::REG_CHG_DTLS_00, &mut details)?;
        Ok(ChargerStatus {
            int_ok: self.read(PMIC_ADDRESS, charger::REG_CHG_INT_OK)?,
            details,
            cnfg_00: self.read(PMIC_ADDRESS, charger::REG_CHG_CNFG_00)?,
            cnfg_02: self.read(PMIC_ADDRESS, charger::REG_CHG_CNFG_02)?,
            cnfg_04: self.read(PMIC_ADDRESS, charger::REG_CHG_CNFG_04)?,
            cnfg_09: self.read(PMIC_ADDRESS, charger::REG_CHG_CNFG_09)?,
        })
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
