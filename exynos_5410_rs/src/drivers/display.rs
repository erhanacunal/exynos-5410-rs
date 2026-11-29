//! The GT-I9500's display from reset, with this crate's code only: the DSI master, the panel
//! and FIMD1 (straight to the DSI master, mDNIe bypassed), scanning out a buffer of the
//! caller's.
//!
//! The sequence `fimd_test` measured working (keys `a` and `z`): panel off if it was on, FIMD
//! stopped, [`Dsim::init`] with the panel reset inside it, the path FIFO reset, the panel's
//! power-on commands with a brightness level, [`fimd::init`]. The PMIC's display supplies
//! (LDO25, LDO28) are left as they are: on, as SBOOT leaves them.

use crate::drivers::dsim::{self, Dsim};
use crate::drivers::fimd::{self, Framebuffer, Path, Window};
use crate::drivers::mct::Mct;
use crate::drivers::s6e8fa0::{self, Brightness, aid};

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
pub fn init(fb: &Framebuffer, calibration: Option<&aid::Calibration>, level: usize) -> Result<(), dsim::Error> {
    assert!(fb.width == WIDTH && fb.height == HEIGHT, "the buffer must be {}x{}", WIDTH, HEIGHT);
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
pub fn set_brightness(calibration: &aid::Calibration, level: usize) -> Result<(), dsim::Error> {
    Brightness::level(calibration, level).write(&Dsim::new())
}
