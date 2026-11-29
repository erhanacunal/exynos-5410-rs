//! The GT-I9500's two touch keys under the screen, menu (left) and back (right): a Cypress
//! controller at 0x20 on a bit-banged I2C bus, with the keys' LEDs.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-input.c` (`touchkey_pdata`,
//! `gpio_i2c_data8`: clock GPK0(6), data GPK0(7), interrupt GPH1(3) on a falling edge,
//! `gpio-exynos5410-3g-rev00.h:120,210`), `drivers/input/keyboard/cypress/cypress-touchkey.c`
//! and `include/linux/i2c/touchkey_i2c.h`.
//!
//! Supplies (`board-universal5410-pmic-sec.c`): LDO30 `vtouch_1.8v`, the controller, and LDO38
//! `vtouch_3.3v`, the LEDs (2.5 to 3.3 V); both off as SBOOT leaves them (measured with
//! `pmic_test`). The driver powers the controller, waits 50 ms, reads its versions, asks
//! firmware newer than 0x11 for one report per key ("dual detection"), then turns the LEDs'
//! supply on.
//!
//! Registers, as SMBus block transfers from register 0: byte 0 the key event, 1 the firmware
//! version, 2 the module version. A write of one byte to register 0 is a command (LEDs on 0x10,
//! off 0x20). On firmware newer than 0x11, byte 0 holds two bits per key (menu bits 0-1, back
//! 2-3): 1 pressed, 2 released; on older firmware the key number (bits 0-2, 1 menu, 2 back) and
//! bit 3 set on release. The kernel picks the decoding by the firmware version, not by whether
//! dual detection took, and so does [`TouchKey::read_events`]: measured, firmware 0x12 reports
//! two bits per key even when the dual detection flag did not read 1 after a power cycle.
//! From power-on the flag reads 1 on the second try (measured, every time).

use crate::drivers::eint::GroupInt;
use crate::drivers::gpio::{self, Pin, Pull};
use crate::drivers::hsi2c;
use crate::drivers::i2c_gpio::{self, I2cGpio};
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{self, Mode, S2mps11};

/// The controller's 7-bit address on its bus.
pub const ADDRESS: u8 = 0x20;
/// Interrupt (`GPIO_2_TOUCH_INT`, GPH1(3)): falls when a key changes.
pub const INTERRUPT: Pin = gpio::GPH1.pin(3);
/// The interrupt as a grouped GPIO interrupt: GPH1 is group 20 of the "right top" block
/// (`gpio-samsung.c:3866-3886`: A0-C0 0-7, C1-C3 8-10, D1 11, E0 12 ... H0 19, H1 20), whose
/// SPI is 45. The kernel triggers it on a falling edge.
pub const INTERRUPT_LINE: GroupInt = GroupInt::new(INTERRUPT, 20);
/// Clock (`GPIO_2_TOUCH_SCL_18V`, GPK0(6)) and data (`GPIO_2_TOUCH_SDA_18V`, GPK0(7)).
pub const BUS: I2cGpio = I2cGpio::new(gpio::GPK0.pin(6), gpio::GPK0.pin(7));

const KEYCODE_REG: u8 = 0x00;
const CMD_LED_ON: u8 = 0x10;
const CMD_LED_OFF: u8 = 0x20;
/// `TK_DUAL_REG`, `TK_CMD_DUAL_DETECTION`, `TK_BIT_DETECTION_CONFIRM`.
const DUAL_REG: u8 = 0x18;
const DUAL_COMMAND: [u8; 3] = [0x01, 0x00, 0xEE];
/// `CYPRESS_DETECTION_FLAG`: reads 1 once dual detection is on.
const DUAL_FLAG_REG: u8 = 0x1B;
/// Firmware above this supports dual detection (`TK_MULTI_FW_VER`).
const MULTI_FIRMWARE: u8 = 0x11;
/// Tries of the dual detection command (`cypress_touchkey_interrupt_set_dual`'s `retry = 5`).
const DUAL_TRIES: u8 = 5;
/// The controller's start-up wait (`msleep(50)` after `power_on(1)`), ms.
const POWER_UP_MS: u64 = 50;

/// LDO of the controller (`vtouch_1.8v`).
pub const LDO_TOUCHKEY: u8 = 30;
/// LDO of the keys' LEDs (`vtouch_3.3v`).
pub const LDO_LED: u8 = 38;

/// Why a touch key operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// On the bit-banged bus.
    Bus(i2c_gpio::Error),
    /// Talking to the PMIC.
    Pmic(hsi2c::Error),
    /// A supply did not take the mode it was given: its state read back.
    Supply(s2mps11::Ldo),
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

/// One of the keys.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    /// Left of the home key (`KEY_MENU`).
    Menu,
    /// Right of the home key (`KEY_BACK`).
    Back,
}

/// A key going down or up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    #[allow(missing_docs)]
    pub key: Key,
    #[allow(missing_docs)]
    pub pressed: bool,
}

/// What the controller reported at start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Firmware version (register 1).
    pub firmware: u8,
    /// Module version (register 2).
    pub module: u8,
    /// Whether the dual detection flag read 1, and on which try (1 to 5); `None` if it never
    /// did or the firmware has none.
    pub dual: Option<u8>,
    /// The last value the flag read.
    pub dual_flag: u8,
}

/// The touch key controller.
pub struct TouchKey {
    /// Firmware newer than 0x11: two bits per key in the event register.
    multi: bool,
}

impl Default for TouchKey {
    fn default() -> Self {
        Self::new()
    }
}

fn set_supply(pmic: &S2mps11, number: u8, mode: Mode) -> Result<(), Error> {
    let ldo = pmic.set_ldo_mode(number, mode)?;
    if ldo.mode != mode {
        return Err(Error::Supply(ldo));
    }
    Ok(())
}

impl TouchKey {
    /// The controller, not yet powered.
    pub const fn new() -> Self {
        Self { multi: false }
    }

    /// Powers the controller (LDO30), releases its bus, waits for it to start, reads its
    /// versions and sets dual detection up on firmware that has it (`touchkey_power_on`,
    /// `touchkey_i2c_check`, `cypress_touchkey_interrupt_set_dual`). Sets HS-I2C1 up for the
    /// PMIC. The LEDs stay off: [`set_led`](Self::set_led).
    pub fn power_on(&mut self) -> Result<Info, Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        INTERRUPT.set_input(Pull::None);
        BUS.init();
        set_supply(&pmic, LDO_TOUCHKEY, Mode::On)?;
        let mct = Mct::new();
        mct.delay_ms(POWER_UP_MS);
        let mut data = [0u8; 3];
        BUS.write_read(ADDRESS, &[KEYCODE_REG], &mut data)?;
        let mut info = Info {
            firmware: data[1],
            module: data[2],
            dual: None,
            dual_flag: 0,
        };
        self.multi = info.firmware > MULTI_FIRMWARE;
        if self.multi {
            let mut command = [0u8; 4];
            command[0] = DUAL_REG;
            command[1..].copy_from_slice(&DUAL_COMMAND);
            for attempt in 1..=DUAL_TRIES {
                if BUS.write(ADDRESS, &command).is_err() {
                    mct.delay_ms(30);
                    continue;
                }
                mct.delay_ms(50);
                let mut flag = [0u8];
                if BUS
                    .write_read(ADDRESS, &[DUAL_FLAG_REG], &mut flag)
                    .is_err()
                {
                    mct.delay_ms(30);
                    continue;
                }
                info.dual_flag = flag[0];
                if flag[0] == 1 {
                    info.dual = Some(attempt);
                    break;
                }
            }
        }
        Ok(info)
    }

    /// Turns the LEDs and the controller off (LDO38, LDO30), and pulls the bus lines down as
    /// `touchkey_suspend` does.
    pub fn power_off(&mut self) -> Result<(), Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        set_supply(&pmic, LDO_LED, Mode::Off)?;
        set_supply(&pmic, LDO_TOUCHKEY, Mode::Off)?;
        let (scl, sda) = BUS.pins();
        scl.set_input(Pull::Down);
        sda.set_input(Pull::Down);
        Ok(())
    }

    /// Turns the keys' LEDs on or off: their supply (LDO38) and the controller's command.
    pub fn set_led(&self, on: bool) -> Result<(), Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        if on {
            set_supply(&pmic, LDO_LED, Mode::On)?;
        }
        BUS.write(
            ADDRESS,
            &[KEYCODE_REG, if on { CMD_LED_ON } else { CMD_LED_OFF }],
        )?;
        if !on {
            set_supply(&pmic, LDO_LED, Mode::Off)?;
        }
        Ok(())
    }

    /// Reads the key event register (byte 0) and decodes it: up to one event per key.
    /// Read it when [`INTERRUPT`] has fallen.
    pub fn read_events(&self) -> Result<([Option<Event>; 2], u8), Error> {
        let mut data = [0u8; 3];
        BUS.write_read(ADDRESS, &[KEYCODE_REG], &mut data)?;
        Ok((self.decode(data[0]), data[0]))
    }

    fn decode(&self, byte: u8) -> [Option<Event>; 2] {
        let mut events = [None; 2];
        if self.multi {
            for (i, key) in [Key::Menu, Key::Back].into_iter().enumerate() {
                match (byte >> (2 * i)) & 3 {
                    1 => events[i] = Some(Event { key, pressed: true }),
                    2 => {
                        events[i] = Some(Event {
                            key,
                            pressed: false,
                        })
                    }
                    _ => {}
                }
            }
        } else {
            let key = match byte & 0x7 {
                1 => Key::Menu,
                2 => Key::Back,
                _ => return events,
            };
            events[0] = Some(Event {
                key,
                pressed: byte & 0x8 == 0,
            });
        }
        events
    }
}
