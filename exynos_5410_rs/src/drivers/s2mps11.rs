//! The Samsung S2MPS11 PMIC: its registers, and the state of its LDO regulators.
//!
//! On HS-I2C1 at 0x66 ([`soc::PMIC_I2C`], [`soc::PMIC_ADDRESS`]). Register indices:
//! `include/linux/mfd/samsung/s2mps11.h` (`enum s2mps11_reg`, consecutive from 0); LDO
//! encoding: `drivers/regulator/s2mps11.c`.
//!
//! An LDO's control register holds the voltage selector in bits 0-5 and the operating mode in
//! bits 6-7 (`s2mps11_opmode_reg`): 3 on, 2 low-power, 1 on while the AP's `PWREN` is high
//! ("standby" in the kernel's terms), 0 off.
//!
//! The display's supplies (`mach-exynos/board-universal5410-pmic-sec.c`, the S2MPS11 board
//! file; `board-universal5410-pmic-max.c` is for MAX77802 boards and maps them differently):
//! LDO25 is `vcc_1.8v_lcd` (shared with `touch_1.8v_s`), LDO28 `vcc_2.8v_lcd`, LDO6 and LDO7
//! the SoC's MIPI 1.0 V and 1.8 V. Measured with the bootloader's display on: LDO25 on at
//! 1.8 V, LDO28 on at 3.0 V, LDO6/LDO7 on with `PWREN`.

use crate::drivers::hsi2c::{self, Hsi2c};
use crate::soc;

/// `S2MPS11_REG_ID`: chip ID and revision.
pub const REG_ID: u8 = 0x00;
/// `S2MPS11_REG_INT1`, the first of three interrupt registers, cleared when read.
pub const REG_INT1: u8 = 0x01;
/// `S2MPS11_REG_INT1M`, first interrupt mask register (a set bit masks); `INT2M` and `INT3M`
/// follow.
pub const REG_INT1M: u8 = 0x04;
/// `S2MPS11_IRQ_RTCA0_MASK`, in `INT2` and `INT2M`: the RTC's alarm 0.
pub const INT2_RTCA0: u8 = 1 << 2;
/// The PMIC's interrupt line to the SoC: `AP_PMIC_IRQ`, EINT7, GPX0(7), low while an unmasked
/// interrupt is pending (`board-universal5410-pmic-sec.c` `sec_cfg_irq`).
pub const IRQ_PIN: crate::drivers::gpio::Pin = crate::drivers::gpio::GPX0.pin(7);
/// `S2MPS11_REG_ST1`: status (power key, charger, RTC alarms).
pub const REG_ST1: u8 = 0x07;
/// `S2MPS11_REG_OFFSRC`: the cause of the last power-off.
pub const REG_OFFSRC: u8 = 0x09;
/// `S2MPS11_REG_PWRONSRC`: the cause of the last power-on.
pub const REG_PWRONSRC: u8 = 0x0A;
/// `S2MPS11_REG_CTRL1`.
pub const REG_CTRL1: u8 = 0x0C;
/// `S2MPS11_REG_L1CTRL`; LDO n's control register is `REG_L1CTRL + n - 1`.
pub const REG_L1CTRL: u8 = 0x3D;
/// Number of LDOs.
pub const LDOS: u8 = 38;
/// `S2MPS11_REG_B1CTRL1`; for bucks 1 to 4, buck n's control register (mode in bits 6-7, as
/// an LDO's) is `REG_B1CTRL1 + 2 * (n - 1)` and its voltage register the one after it
/// (`s2mps11_get_register`, `s2mps11_get_voltage_register`).
pub const REG_B1CTRL1: u8 = 0x25;
/// The buck of the GPU's `vdd_g3d` (`board-universal5410-pmic-sec.c`, `s2m_buck4_consumer`).
pub const BUCK_G3D: u8 = 4;
/// The buck of the Cortex-A15 cluster's `vdd_arm` (`s2m_buck2_consumer`).
pub const BUCK_ARM: u8 = 2;
/// The buck of the Cortex-A7 cluster's `vdd_kfc` (`s2m_buck6_consumer`).
pub const BUCK_KFC: u8 = 6;
/// `S2MPS11_REG_B6CTRL1`: buck 6's control register, its voltage register after it.
pub const REG_B6CTRL1: u8 = 0x33;
/// `S2MPS11_REG_RAMP`: bits 6-7 buck 2's ramp rate (6.25 mV/µs shifted left by the field,
/// `get_ramp_delay`), bit 3 its ramp enable, bit 0 buck 6's.
pub const REG_RAMP: u8 = 0x10;
/// `S2MPS11_REG_RAMP_BUCK`: bits 4-5 the ramp rate of bucks 1 and 6, as [`REG_RAMP`]'s.
pub const REG_RAMP_BUCK: u8 = 0x11;

/// LDO of the SoC's MIPI 1.0 V (`vmipi_1.0v_ap`).
pub const LDO_MIPI_1V0: u8 = 6;
/// LDO of the SoC's MIPI 1.8 V (`vmipi_1.8v_ap`).
pub const LDO_MIPI_1V8: u8 = 7;
/// LDO of the panel's 1.8 V (`vcc_1.8v_lcd`), also the touch controller's `touch_1.8v_s`.
pub const LDO_LCD_1V8: u8 = 25;
/// LDO of the panel's 2.8 V (`vcc_2.8v_lcd`), at 3.0 V as the bootloader leaves it.
pub const LDO_LCD_2V8: u8 = 28;
/// LDO of the touch controller's 3.3 V analog supply (`tsp_avdd`).
pub const LDO_TSP_AVDD: u8 = 17;
/// LDO of the touch controller's 1.8 V (`touch_1.8v`).
pub const LDO_TOUCH_1V8: u8 = 32;

/// The LDOs with 25 mV steps from 0.8 V (`ldo_voltage_val2`); the others step by 50 mV.
const FINE_LDOS: [u8; 7] = [1, 6, 11, 22, 23, 27, 35];

/// How an LDO runs, bits 6-7 of its control register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Off.
    Off,
    /// On while the AP's `PWREN` is high.
    OnWithPwren,
    /// On, low-power.
    LowPower,
    /// On.
    On,
}

impl Mode {
    /// Bits 6-7 of the control register.
    pub const fn bits(self) -> u8 {
        match self {
            Mode::Off => 0,
            Mode::OnWithPwren => 1,
            Mode::LowPower => 2,
            Mode::On => 3,
        }
    }
}

/// The state of one LDO.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ldo {
    /// LDO number, 1 to 38.
    pub number: u8,
    /// Its control register as read.
    pub raw: u8,
    /// Its mode.
    pub mode: Mode,
    /// The voltage it is set to, in millivolts.
    pub millivolts: u32,
}

/// The state of one of bucks 1 to 4 and 6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buck {
    /// Buck number, 1 to 4 or 6.
    pub number: u8,
    /// Its control register as read.
    pub control: u8,
    /// Its voltage register as read.
    pub selector: u8,
    /// Its mode.
    pub mode: Mode,
    /// The voltage it is set to, in microvolts: 0.6 V plus 6.25 mV per step
    /// (`buck_voltage_val1`).
    pub microvolts: u32,
}

/// The PMIC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct S2mps11 {
    bus: Hsi2c,
}

impl Default for S2mps11 {
    fn default() -> Self {
        Self::new()
    }
}

impl S2mps11 {
    /// The GT-I9500's PMIC, on [`soc::PMIC_I2C`].
    pub const fn new() -> Self {
        Self { bus: Hsi2c::new(soc::PMIC_I2C) }
    }

    /// The bus it is on.
    pub const fn bus(&self) -> Hsi2c {
        self.bus
    }

    /// Reads register `reg`.
    pub fn read(&self, reg: u8) -> Result<u8, hsi2c::Error> {
        let mut value = [0];
        self.bus.write_read(soc::PMIC_ADDRESS, &[reg], &mut value)?;
        Ok(value[0])
    }

    /// Reads `buffer.len()` consecutive registers from `reg`.
    pub fn read_many(&self, reg: u8, buffer: &mut [u8]) -> Result<(), hsi2c::Error> {
        self.bus.write_read(soc::PMIC_ADDRESS, &[reg], buffer)
    }

    /// Writes register `reg`. A wrong value can switch off a supply the SoC runs on.
    pub fn write(&self, reg: u8, value: u8) -> Result<(), hsi2c::Error> {
        self.bus.write(soc::PMIC_ADDRESS, &[reg, value])
    }

    /// Decodes LDO `number`'s control register value `raw`.
    pub fn decode_ldo(number: u8, raw: u8) -> Ldo {
        let (step, max) = if FINE_LDOS.contains(&number) { (25, 2375) } else { (50, 3950) };
        let mode = match raw >> 6 {
            0 => Mode::Off,
            1 => Mode::OnWithPwren,
            2 => Mode::LowPower,
            _ => Mode::On,
        };
        Ldo { number, raw, mode, millivolts: (800 + u32::from(raw & 0x3F) * step).min(max) }
    }

    /// The state of LDO `number`, 1 to [`LDOS`].
    ///
    /// # Panics
    ///
    /// If `number` is out of range.
    pub fn ldo(&self, number: u8) -> Result<Ldo, hsi2c::Error> {
        assert!((1..=LDOS).contains(&number));
        Ok(Self::decode_ldo(number, self.read(REG_L1CTRL + number - 1)?))
    }

    /// The control register of buck `number`, 1 to 4 or 6 (all 0.6 V plus 6.25 mV a step,
    /// `buck_voltage_val1`); its voltage register is the next one.
    ///
    /// # Panics
    ///
    /// If `number` is out of range.
    const fn buck_register(number: u8) -> u8 {
        match number {
            1..=4 => REG_B1CTRL1 + 2 * (number - 1),
            BUCK_KFC => REG_B6CTRL1,
            _ => panic!("not a buck with 6.25 mV steps"),
        }
    }

    /// The state of buck `number`, 1 to 4 or 6. These supply the SoC's cores, memory and GPU;
    /// see [`set_buck_voltage`](Self::set_buck_voltage).
    ///
    /// # Panics
    ///
    /// If `number` is out of range.
    pub fn buck(&self, number: u8) -> Result<Buck, hsi2c::Error> {
        let mut raw = [0u8; 2];
        self.read_many(Self::buck_register(number), &mut raw)?;
        let mode = match raw[0] >> 6 {
            0 => Mode::Off,
            1 => Mode::OnWithPwren,
            2 => Mode::LowPower,
            _ => Mode::On,
        };
        Ok(Buck { number, control: raw[0], selector: raw[1], mode, microvolts: 600_000 + u32::from(raw[1]) * 6250 })
    }

    /// The ramp rate of buck 2 as the PMIC is set, in µV per µs: 6250 shifted left by
    /// [`REG_RAMP`]'s bits 6-7 (the board file asks for 12 mV/µs, field 1).
    pub fn buck2_ramp_uv_per_us(&self) -> Result<u32, hsi2c::Error> {
        Ok(6250 << (self.read(REG_RAMP)? >> 6))
    }

    /// The ramp rate of bucks 1 and 6, in µV per µs: [`REG_RAMP_BUCK`]'s bits 4-5, as
    /// [`buck2_ramp_uv_per_us`](Self::buck2_ramp_uv_per_us) (the board file asks for 12 mV/µs).
    pub fn buck16_ramp_uv_per_us(&self) -> Result<u32, hsi2c::Error> {
        Ok(6250 << ((self.read(REG_RAMP_BUCK)? >> 4) & 3))
    }

    /// Sets buck `number`'s voltage, rounded down to its 6.25 mV step, and returns its state
    /// read back. The PMIC ramps to it: a caller raising the voltage waits for
    /// [`buck2_ramp_uv_per_us`](Self::buck2_ramp_uv_per_us) before relying on it.
    ///
    /// These bucks supply the SoC's cores, memory and GPU: a voltage too low for what runs
    /// on them stops the phone, and the PMIC keeps the setting through a restart of the SoC.
    /// Only [`cpufreq`](crate::cpufreq) sets `vdd_arm` and [`kfcfreq`](crate::kfcfreq)
    /// `vdd_kfc`, from the kernel's tables.
    ///
    /// # Panics
    ///
    /// If `number` is out of range, or `microvolts` is outside 0.6-1.5 V (the board's
    /// constraints for bucks 2 and 6).
    pub fn set_buck_voltage(&self, number: u8, microvolts: u32) -> Result<Buck, hsi2c::Error> {
        assert!((600_000..=1_500_000).contains(&microvolts));
        self.write(Self::buck_register(number) + 1, ((microvolts - 600_000) / 6250) as u8)?;
        self.buck(number)
    }

    /// Sets LDO `number`'s mode, keeping its voltage (`s2mps11_reg_enable` /
    /// `_disable`: a read-modify-write of bits 6-7), and returns its state read back.
    ///
    /// Switching off an LDO the SoC or the memory runs on stops the phone: only the supplies of
    /// devices this code drives should be touched. The PMIC keeps the setting through a
    /// restart of the SoC.
    ///
    /// # Panics
    ///
    /// If `number` is out of range.
    pub fn set_ldo_mode(&self, number: u8, mode: Mode) -> Result<Ldo, hsi2c::Error> {
        let ldo = self.ldo(number)?;
        self.write(REG_L1CTRL + number - 1, (ldo.raw & 0x3F) | (mode.bits() << 6))?;
        self.ldo(number)
    }

    /// The voltage selector (bits 0-5) of LDO `number` for `millivolts`, rounded down to its
    /// step; `None` below 0.8 V or above its range.
    pub fn ldo_selector(number: u8, millivolts: u32) -> Option<u8> {
        let (step, max) = if FINE_LDOS.contains(&number) { (25, 2375) } else { (50, 3950) };
        if !(800..=max).contains(&millivolts) {
            return None;
        }
        Some(((millivolts - 800) / step) as u8)
    }

    /// Sets LDO `number`'s mode and voltage in one write (the kernel's `apply_uV` at boot, then
    /// enable), and returns its state read back. The cautions of
    /// [`set_ldo_mode`](Self::set_ldo_mode) apply.
    ///
    /// # Panics
    ///
    /// If `number` is out of range, or `millivolts` is not a voltage of that LDO.
    pub fn set_ldo(&self, number: u8, mode: Mode, millivolts: u32) -> Result<Ldo, hsi2c::Error> {
        assert!((1..=LDOS).contains(&number));
        let selector = Self::ldo_selector(number, millivolts).expect("a voltage of this LDO");
        self.write(REG_L1CTRL + number - 1, selector | (mode.bits() << 6))?;
        self.ldo(number)
    }
}
