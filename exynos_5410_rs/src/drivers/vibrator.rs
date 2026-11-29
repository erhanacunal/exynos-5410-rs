//! The vibration motor: a linear resonant actuator driven by the MAX77803's haptic driver, which
//! takes its drive from PWM timer 0.
//!
//! From the vendor kernel (`CONFIG_VIBETONZ`, `CONFIG_MOTOR_DRV_MAX77803`):
//! `mach-exynos/board-universal5410-vibrator.c` (GPB2(0) as TOUT0, timer 0),
//! `board-universal5410-mfd.c` (`max77803_haptic_pdata`), `drivers/motor/max77803_haptic.c`,
//! and `board-universal5410-pmic-sec.c` (the motor's supply, LDO14 `vcc_3.0v_motor` at 3.0 V).
//!
//! Three parts, switched on in this order and off in the reverse (`haptic_work`):
//!
//! 1. the MAX77803 ([`max77803`]): `LSCNFG` bit 7, and haptic `CONFIG2` = LRA, external PWM,
//!    divider 128, plus `MOTOR_EN`;
//! 2. PWM timer 0 ([`pwm`]) on GPB2(0): period 38054 ns (26.3 kHz), from `aclk_66` / 2 / 2 as
//!    the kernel's prescaler and divider give;
//! 3. LDO14.
//!
//! The duty sets the strength: at about half the period the drive is zero, and it grows to full
//! at 97 % (`pwm_value_store`: 18525 ns is 0, 37050 ns is 100). Android's vibrator (timed
//! output) runs at 50, 27787 ns.

use crate::drivers::gpio::{self, Pin, Pull};
use crate::drivers::hsi2c;
use crate::drivers::i2c_gpio;
use crate::drivers::max77803::{self, Max77803, haptic};
use crate::drivers::mct::Mct;
use crate::drivers::pwm::{self, Pwm};
use crate::drivers::s2mps11::{self, Mode, S2mps11};

/// The motor's supply (`vcc_3.0v_motor`).
pub const LDO_MOTOR: u8 = 14;
/// Its voltage, mV.
pub const MOTOR_MILLIVOLTS: u32 = 3000;
/// The PWM output (`GPIO_VIBTONE_PWM`, GPB2(0)) and its function, TOUT0.
pub const PWM_PIN: Pin = gpio::GPB2.pin(0);
/// GPB2(0)'s TOUT0 function (`GPD0_0_TOUT` in the board file, 2).
pub const PWM_FUNCTION: u32 = 2;
/// The PWM timer (`pwm_id`).
pub const PWM: Pwm = Pwm::new(0);
/// The PWM period (`period`), ns.
pub const PERIOD_NS: u32 = 38054;
/// The duty at strength 0 and at 100, ns (`pwm_value_store`).
pub const DUTY_ZERO_NS: u32 = 18525;
/// See [`DUTY_ZERO_NS`].
pub const DUTY_FULL_NS: u32 = 37050;
/// Android's strength (`pwm_val`).
pub const DEFAULT_STRENGTH: u8 = 50;
/// `CONFIG2` with the motor stopped (`reg2`).
pub const CONFIG2: u8 = haptic::MOTOR_LRA | haptic::DIVIDER_128;
/// `LSCNFG`'s bit set while the motor runs.
pub const LSCNFG_HAPTIC: u8 = 0x80;

/// Why a vibrator operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// On the MAX77803's bus.
    Bus(i2c_gpio::Error),
    /// Talking to the S2MPS11.
    Pmic(hsi2c::Error),
    /// The motor's supply did not take the setting: its state read back.
    Supply(s2mps11::Ldo),
    /// The PWM refused the setting.
    Pwm(pwm::Error),
}

impl From<i2c_gpio::Error> for Error {
    fn from(error: i2c_gpio::Error) -> Self {
        Error::Bus(error)
    }
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Error::Pmic(error)
    }
}

impl From<pwm::Error> for Error {
    fn from(error: pwm::Error) -> Self {
        Error::Pwm(error)
    }
}

/// What [`Vibrator::init`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// The MAX77803's `PMIC_ID1`.
    pub pmic_id1: u8,
    /// Its `PMIC_ID2`: revision bits 0-2, version 3-7.
    pub pmic_id2: u8,
    /// The haptic driver's `REV`.
    pub haptic_rev: u8,
    /// The PWM's input clock, Hz.
    pub pwm_hz: u32,
}

/// Everything the motor depends on, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    /// LDO14.
    pub supply: Result<s2mps11::Ldo, hsi2c::Error>,
    /// The MAX77803's `LSCNFG`.
    pub lscnfg: Result<u8, i2c_gpio::Error>,
    /// The haptic registers, `STATUS` to `REV`.
    pub haptic: Result<[u8; haptic::REGISTERS], i2c_gpio::Error>,
    /// GPB2(0)'s function and pull bits.
    pub pin: (u32, u32),
    /// Timer 0.
    pub pwm: pwm::Registers,
}

/// The motor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vibrator {
    strength: u8,
    running: bool,
}

impl Default for Vibrator {
    fn default() -> Self {
        Self::new()
    }
}

/// The PWM duty for `strength` (0 to 100), ns.
pub const fn duty_ns(strength: u8) -> u32 {
    let strength = if strength > 100 { 100 } else { strength } as u32;
    DUTY_ZERO_NS + strength * (DUTY_FULL_NS - DUTY_ZERO_NS) / 100
}

/// Reads what the motor depends on, changing nothing.
pub fn state() -> State {
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let chip = Max77803::new();
    chip.init();
    let mut registers = [0u8; haptic::REGISTERS];
    State {
        supply: pmic.ldo(LDO_MOTOR),
        lscnfg: chip.read(max77803::PMIC_ADDRESS, max77803::REG_LSCNFG),
        haptic: chip
            .read_many(max77803::HAPTIC_ADDRESS, haptic::REG_STATUS, &mut registers)
            .map(|()| registers),
        pin: (PWM_PIN.function(), PWM_PIN.pull_bits()),
        pwm: PWM.registers(),
    }
}

impl Vibrator {
    /// The motor, not yet set up; strength [`DEFAULT_STRENGTH`].
    pub const fn new() -> Self {
        Self {
            strength: DEFAULT_STRENGTH,
            running: false,
        }
    }

    /// Sets everything up with the motor stopped, as the kernel's probe and `haptic_work`'s
    /// off path leave it: LDO14 off at 3.0 V, the MAX77803's haptic driver configured but not
    /// enabled, GPB2(0) as TOUT0, timer 0's clock (prescaler 2, divider 2) and period. Sets
    /// HS-I2C1 up for the PMIC.
    pub fn init(&mut self) -> Result<Info, Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        let chip = Max77803::new();
        chip.init();
        let supply = pmic.set_ldo(LDO_MOTOR, Mode::Off, MOTOR_MILLIVOLTS)?;
        if supply.mode != Mode::Off || supply.millivolts != MOTOR_MILLIVOLTS {
            return Err(Error::Supply(supply));
        }
        let info = Info {
            pmic_id1: chip.read(max77803::PMIC_ADDRESS, max77803::REG_PMIC_ID1)?,
            pmic_id2: chip.read(max77803::PMIC_ADDRESS, max77803::REG_PMIC_ID2)?,
            haptic_rev: chip.read(max77803::HAPTIC_ADDRESS, haptic::REG_REV)?,
            pwm_hz: {
                pwm::enable_clock();
                PWM.stop();
                PWM.set_clock(1, 1);
                PWM.input_hz()
            },
        };
        PWM.config(PERIOD_NS, duty_ns(self.strength))?;
        PWM_PIN.set_function(PWM_FUNCTION, Pull::None);
        chip.update(
            max77803::PMIC_ADDRESS,
            max77803::REG_LSCNFG,
            0,
            LSCNFG_HAPTIC,
        )?;
        chip.write(max77803::HAPTIC_ADDRESS, haptic::REG_CONFIG2, CONFIG2)?;
        self.running = false;
        Ok(info)
    }

    /// The strength, 0 to 100.
    pub fn strength(&self) -> u8 {
        self.strength
    }

    /// Sets the strength (0 to 100, clamped); applies from the PWM's next period if running.
    /// Returns the period and duty in PWM ticks.
    pub fn set_strength(&mut self, strength: u8) -> Result<(u32, u32), Error> {
        self.strength = strength.min(100);
        Ok(PWM.config(PERIOD_NS, duty_ns(self.strength))?)
    }

    /// Whether it is running.
    pub fn is_running(&self) -> bool {
        self.running
    }

    /// Starts the motor: the MAX77803's haptic driver, the PWM, then LDO14.
    pub fn on(&mut self) -> Result<(), Error> {
        if self.running {
            return Ok(());
        }
        let chip = Max77803::new();
        chip.update(
            max77803::PMIC_ADDRESS,
            max77803::REG_LSCNFG,
            LSCNFG_HAPTIC,
            LSCNFG_HAPTIC,
        )?;
        chip.write(
            max77803::HAPTIC_ADDRESS,
            haptic::REG_CONFIG2,
            CONFIG2 | haptic::MOTOR_EN,
        )?;
        PWM.config(PERIOD_NS, duty_ns(self.strength))?;
        PWM.start();
        self.running = true;
        let supply = S2mps11::new().set_ldo_mode(LDO_MOTOR, Mode::On)?;
        if supply.mode != Mode::On {
            return Err(Error::Supply(supply));
        }
        Ok(())
    }

    /// Stops the motor: LDO14, the PWM, then the haptic driver. Tries every step even when one
    /// fails, and returns the first error.
    pub fn off(&mut self) -> Result<(), Error> {
        let supply = S2mps11::new()
            .set_ldo_mode(LDO_MOTOR, Mode::Off)
            .map_err(Error::from)
            .and_then(|supply| {
                if supply.mode == Mode::Off {
                    Ok(())
                } else {
                    Err(Error::Supply(supply))
                }
            });
        PWM.stop();
        let chip = Max77803::new();
        let lscnfg = chip.update(
            max77803::PMIC_ADDRESS,
            max77803::REG_LSCNFG,
            0,
            LSCNFG_HAPTIC,
        );
        let config2 = chip.write(max77803::HAPTIC_ADDRESS, haptic::REG_CONFIG2, CONFIG2);
        self.running = false;
        supply
            .and(lscnfg.map(|_| ()).map_err(Error::from))
            .and(config2.map_err(Error::from))
    }

    /// Runs the motor for `ms` milliseconds, waiting meanwhile.
    pub fn pulse(&mut self, ms: u64) -> Result<(), Error> {
        let result = self.on();
        if result.is_ok() {
            Mct::new().delay_ms(ms);
        }
        let stopped = self.off();
        result.and(stopped)
    }

    /// Plays `pattern`: alternately on and off times in ms, starting with on.
    pub fn play(&mut self, pattern: &[u64]) -> Result<(), Error> {
        let mct = Mct::new();
        for (i, &ms) in pattern.iter().enumerate() {
            if i % 2 == 0 {
                self.pulse(ms)?;
            } else {
                mct.delay_ms(ms);
            }
        }
        Ok(())
    }
}
