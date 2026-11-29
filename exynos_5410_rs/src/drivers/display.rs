//! The GT-I9500's display from reset, with this crate's code only: the DSI master, the panel
//! and FIMD1 (straight to the DSI master, mDNIe bypassed), scanning out a buffer of the
//! caller's.
//!
//! [`init`] is the sequence `fimd_test` measured working (keys `a` and `z`): panel off if it was
//! on, FIMD stopped, [`Dsim::init`] with the panel reset inside it, the path FIFO reset, the
//! panel's power-on commands with a brightness level, [`fimd::init`]. It leaves the PMIC's
//! display supplies (LDO25, LDO28) as they are: on, as SBOOT leaves them.
//!
//! [`power_off`] and [`power_on`] add the supplies, as the vendor kernel's `lcd_power_on`
//! (`board-universal5410-display.c`) in `s5p_mipi_dsi_enable` / `_disable`: on, LDO28
//! (`vcc_2.8v_lcd`), 5 ms, LDO25 (`vcc_1.8v_lcd`), then the link and the panel reset; off,
//! the panel's power-off commands, LDO25, LDO28, reset held low. LDO25 is also the touch
//! controller's `touch_1.8v_s`: it goes off with the display.

use crate::drivers::dsim::{self, Dsim};
use crate::drivers::fimd::{self, Framebuffer, Path, Window};
use crate::drivers::gpio;
use crate::drivers::hsi2c;
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{self, Mode, S2mps11};
use crate::drivers::s6e8fa0::{self, Brightness, aid};

/// Why a display operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// On the DSI link.
    Dsi(dsim::Error),
    /// Talking to the PMIC.
    Pmic(hsi2c::Error),
    /// A supply did not take the mode it was given: its state read back.
    Supply(s2mps11::Ldo),
}

impl From<dsim::Error> for Error {
    fn from(error: dsim::Error) -> Self {
        Error::Dsi(error)
    }
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Error::Pmic(error)
    }
}

/// The modes the vendor kernel enables them in (`s2mps11_opmode_data`): LDO25 on while
/// `PWREN` is high ("standby"), LDO28 on.
const SUPPLIES: [(u8, Mode); 2] = [
    (s2mps11::LDO_LCD_2V8, Mode::On),
    (s2mps11::LDO_LCD_1V8, Mode::OnWithPwren),
];

/// The window used, as SBOOT and the vendor kernel (`default_win = 2`).
pub const WINDOW: Window = Window::new(2);
/// Screen size, pixels.
pub const WIDTH: u32 = fimd::GT_I9500_TIMING.width;
/// Screen size, lines.
pub const HEIGHT: u32 = fimd::GT_I9500_TIMING.height;

/// Brings the display up from whatever state it is in, scanning out `fb` (`WIDTH` by `HEIGHT`,
/// `0x00RRGGBB` pixels; draw into it first, it shows at once). With a calibration
/// ([`s6e8fa0::read_calibration`], read while the panel is still as SBOOT left it), the panel
/// gets brightness level `level` ([`aid`]); without, it keeps its reset values.
///
/// Takes about 0.4 s, mostly the panel's own delays.
///
/// # Panics
///
/// If `fb` is not `WIDTH` by `HEIGHT`, or `level` is not below [`aid::LEVEL_COUNT`].
pub fn init(
    fb: &Framebuffer,
    calibration: Option<&aid::Calibration>,
    level: usize,
) -> Result<(), Error> {
    assert!(
        fb.width == WIDTH && fb.height == HEIGHT,
        "the buffer must be {}x{}",
        WIDTH,
        HEIGHT
    );
    let brightness = calibration.map(|c| Brightness::level(c, level));
    let dsim = Dsim::new();
    // Fails when the link is not up (nothing to turn off then).
    let _ = s6e8fa0::power_off(&dsim);
    fimd::stop();
    dsim.init(&dsim::GT_I9500_TIMING, s6e8fa0::reset)?;
    fimd::reset_path_fifo();
    Mct::new().delay_ms(18);
    s6e8fa0::power_on(&dsim, brightness.as_ref())?;
    fimd::init(&fimd::GT_I9500_TIMING, WINDOW, fb, Path::Direct);
    Ok(())
}

/// Sets the panel's brightness to level `level` ([`aid`]).
pub fn set_brightness(calibration: &aid::Calibration, level: usize) -> Result<(), Error> {
    Ok(Brightness::level(calibration, level).write(&Dsim::new())?)
}

fn set_supply(pmic: &S2mps11, number: u8, mode: Mode) -> Result<(), Error> {
    let ldo = pmic.set_ldo_mode(number, mode)?;
    if ldo.mode != mode {
        return Err(Error::Supply(ldo));
    }
    Ok(())
}

/// Turns the display off with its supplies: the panel's power-off commands (if the link is
/// up), FIMD stopped, LDO25 and LDO28 off, the panel's reset held low. Sets HS-I2C1 up for the
/// PMIC.
pub fn power_off() -> Result<(), Error> {
    let _ = s6e8fa0::power_off(&Dsim::new());
    fimd::stop();
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    for &(number, _) in SUPPLIES.iter().rev() {
        set_supply(&pmic, number, Mode::Off)?;
    }
    gpio::GPJ1.pin(0).set_output(false);
    Ok(())
}

/// Turns the supplies on (LDO28, 5 ms, LDO25), then [`init`]. Sets HS-I2C1 up for the PMIC.
///
/// After [`power_off`], the panel's calibration must have been read before: read it
/// ([`s6e8fa0::read_calibration`]) while SBOOT's display is on.
pub fn power_on(
    fb: &Framebuffer,
    calibration: Option<&aid::Calibration>,
    level: usize,
) -> Result<(), Error> {
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let mct = Mct::new();
    for (i, &(number, mode)) in SUPPLIES.iter().enumerate() {
        if i > 0 {
            mct.delay_ms(5);
        }
        set_supply(&pmic, number, mode)?;
    }
    init(fb, calibration, level)
}
