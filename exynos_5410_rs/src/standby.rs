//! Light standby, the way a phone sleeps when its power key is pressed: the screen goes dark,
//! the CPU slows down, and the core sleeps until the power key is pressed again.
//!
//! [`enter`] turns the display off with its supplies ([`display::power_off`]), moves the A15
//! cluster to [`STANDBY_MHZ`] ([`cpufreq`]; at its lowest voltage once voltage scaling is on),
//! and sleeps in `wfi` with only the power key's interrupt (GPX2(2), EINT18, on SPI 32) enabled
//! in the GIC. On a short press it puts everything back as it was. [`PowerButton`] tells a
//! short press from a long one while the program runs.
//!
//! The chip stays powered, and DRAM keeps running: this is not suspend to RAM.
//!
//! ```ignore
//! let mut button = PowerButton::new();
//! loop {
//!     match button.poll(mct) {
//!         Some(Press::Short) => { standby::enter(mct, &mut button, Some(screen))?; }
//!         Some(Press::Long) => pmu::power_off(),
//!         None => {}
//!     }
//! }
//! ```
//!
//! # What the caller does
//!
//! Only the display and the CPU clock are handled here. The rest the program turns off before
//! and on after, as only it knows what runs: the touch screen (whose 1.8 V, LDO25, goes off
//! with the display), WiFi, the GPU, the A7 cluster. While it sleeps, IRQs are masked on the
//! calling core and every other interrupt is disabled in the GIC, then enabled again as it was:
//! an interrupt raised meanwhile is taken afterwards. Of the other wake-up pins sharing SPI 32
//! (GPX2, GPX3), all are masked meanwhile. The other cores keep running at the slower clock;
//! they should be idle in `wfi` themselves, or stopped.

use crate::drivers::display;
use crate::drivers::eint::{Eint, Trigger};
use crate::drivers::fimd::Framebuffer;
use crate::drivers::gic::Gic;
use crate::drivers::gpio::{GPX2, GPX3, Pull, keys};
use crate::drivers::mct::Mct;
use crate::drivers::s6e8fa0::aid;
use crate::{cpu, cpufreq, soc};

/// The A15 clock in standby: the slowest of [`cpufreq::LEVELS`].
pub const STANDBY_MHZ: u32 = 200;
/// A press shorter than this is contact bounce, not a press.
const DEBOUNCE_MS: u64 = 30;
/// A press held this long is a [`Press::Long`], reported while still held.
pub const LONG_PRESS_MS: u64 = 2000;
/// How often the key is looked at while held, during [`enter`].
const HELD_POLL_MS: u64 = 10;
const COUNTS_PER_MS: u64 = soc::MCT_CLOCK_HZ as u64 / 1000;
const COUNTS_PER_US: u64 = soc::MCT_CLOCK_HZ as u64 / 1_000_000;
/// The power key's wake-up interrupt.
const POWER_EINT: Eint = Eint::of(keys::POWER);
/// GIC banks of 32 IDs saved and restored around the sleep.
const GIC_BANKS: usize = 8;

/// A press of the power key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Press {
    /// Down for at least [`DEBOUNCE_MS`] and up again before [`LONG_PRESS_MS`]; reported on
    /// release.
    Short,
    /// Down for [`LONG_PRESS_MS`]; reported once, while still held.
    Long,
}

/// Tells presses of the power key apart. Call [`poll`](Self::poll) often, every few
/// milliseconds; [`enter`] does while it sleeps.
#[derive(Debug)]
pub struct PowerButton {
    down_since: Option<u64>,
    long_sent: bool,
}

impl PowerButton {
    /// Makes the key an input without pull, as the board does (`board-universal5410-input.c`).
    pub fn new() -> Self {
        keys::POWER.set_input(Pull::None);
        Self { down_since: None, long_sent: false }
    }

    /// Whether the key is down now. Active low.
    pub fn is_down(&self) -> bool {
        !keys::POWER.read()
    }

    /// Looks at the key, and returns a press once it is one.
    pub fn poll(&mut self, mct: Mct) -> Option<Press> {
        let now = mct.count();
        if self.is_down() {
            let since = *self.down_since.get_or_insert(now);
            if !self.long_sent && now - since >= LONG_PRESS_MS * COUNTS_PER_MS {
                self.long_sent = true;
                return Some(Press::Long);
            }
            return None;
        }
        let since = self.down_since.take()?;
        let long_sent = core::mem::replace(&mut self.long_sent, false);
        (!long_sent && now - since >= DEBOUNCE_MS * COUNTS_PER_MS).then_some(Press::Short)
    }
}

impl Default for PowerButton {
    fn default() -> Self {
        Self::new()
    }
}

/// What the display shows when it comes back: the arguments of [`display::power_on`].
#[derive(Clone, Copy)]
pub struct Screen<'a> {
    /// The buffer it scans out.
    pub fb: &'a Framebuffer,
    /// The panel's calibration, read while SBOOT's display was on.
    pub calibration: Option<&'a aid::Calibration>,
    /// The brightness level.
    pub level: usize,
}

/// What [`enter`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// The press that ended it.
    pub press: Press,
    /// How long it lasted, in microseconds, the display's power off and on included.
    pub standby_us: u64,
    /// How much of that the calling core spent in `wfi`.
    pub slept_us: u64,
    /// Wake-ups of the calling core.
    pub wakes: u32,
    /// The A15 clock before, in standby, and after, in Hz.
    pub before_hz: u32,
    /// See `before_hz`.
    pub standby_hz: u32,
    /// See `before_hz`.
    pub after_hz: u32,
    /// How long the display took to come back, in microseconds; 0 without a [`Screen`].
    pub display_on_us: u64,
}

/// Why [`enter`] could not finish.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Turning the display off failed; nothing else was done.
    DisplayOff(display::Error),
    /// The display did not come back.
    DisplayOn(display::Error),
    /// The CPU clock could not go back: the A15s stay at the rate this holds, in Hz.
    Restore(cpufreq::Error, u32),
}

/// Goes into standby until the power key is pressed, then comes back. With `screen`, the
/// display goes off and comes back showing it; without, it is left alone. The A15 cluster runs
/// at [`STANDBY_MHZ`] meanwhile once [`cpufreq::init`] has run; otherwise at its rate. Call it
/// when a press has been released, as [`PowerButton::poll`] reports a [`Press::Short`]; a key
/// still down ends it at once. A long press ends it too: [`Report::press`] tells, and the
/// caller decides, for example to power off. See the [module documentation](self).
pub fn enter(mct: Mct, button: &mut PowerButton, screen: Option<Screen>) -> Result<Report, Error> {
    let start = mct.count();
    if screen.is_some() {
        display::power_off().map_err(Error::DisplayOff)?;
    }

    let before_hz = cpufreq::arm_hz();
    let before_mhz = (before_hz + 500_000) / 1_000_000;
    let slowed = cpufreq::ceiling_mhz() != 0 && before_mhz != STANDBY_MHZ && cpufreq::set_mhz(STANDBY_MHZ).is_ok();
    let standby_hz = cpufreq::arm_hz();

    let (press, wakes, slept) = wait_press(mct, button);

    let restored = if slowed { cpufreq::set_mhz(cpufreq::floor_level(before_mhz).mhz) } else { Ok(()) };
    let after_hz = cpufreq::arm_hz();

    let mut display_on_us = 0;
    if let Some(screen) = screen {
        let on = mct.count();
        display::power_on(screen.fb, screen.calibration, screen.level).map_err(Error::DisplayOn)?;
        display_on_us = (mct.count() - on) / COUNTS_PER_US;
    }

    restored.map_err(|error| Error::Restore(error, after_hz))?;
    Ok(Report {
        press,
        standby_us: (mct.count() - start) / COUNTS_PER_US,
        slept_us: slept / COUNTS_PER_US,
        wakes,
        before_hz,
        standby_hz,
        after_hz,
        display_on_us,
    })
}

/// Sleeps until `button` reports a press: the key's interrupt, on both edges, wakes the core;
/// while the key is down it is looked at every [`HELD_POLL_MS`] instead, to time the press.
/// Returns the press, the wake-ups and the MCT counts spent in `wfi`.
fn wait_press(mct: Mct, button: &mut PowerButton) -> (Press, u32, u64) {
    let gic = Gic::new();
    let irq_was_masked = cpu::mask_irq();
    let banks = (gic.lines() / 32).min(GIC_BANKS);
    let mut enabled = [0u32; GIC_BANKS];
    for (bank, saved) in enabled.iter_mut().enumerate().take(banks) {
        *saved = gic.enables(bank);
        gic.disable_mask(bank, *saved);
    }
    // The other wake-up pins on SPI 32 masked, as they were noted.
    let mut masked_before = 0u32;
    for (i, pin) in (0..8).map(|n| GPX2.pin(n)).chain((0..8).map(|n| GPX3.pin(n))).enumerate() {
        let eint = Eint::of(pin);
        if eint.is_masked() {
            masked_before |= 1 << i;
        }
        eint.mask();
    }

    POWER_EINT.configure(Trigger::BothEdges, Pull::None);
    POWER_EINT.unmask();
    gic.enable(POWER_EINT.gic_irq());

    let mut wakes = 0;
    let mut slept = 0;
    let press = loop {
        if let Some(press) = button.poll(mct) {
            break press;
        }
        if button.is_down() {
            mct.delay_ms(HELD_POLL_MS);
            POWER_EINT.clear();
            continue;
        }
        let before = mct.count();
        // SAFETY: `dsb` and `wfi` only order memory accesses and suspend the core until an
        // interrupt is pending at its interface; IRQs are masked, so none is taken.
        unsafe { core::arch::asm!("dsb", "wfi", options(nostack, preserves_flags)) };
        slept += mct.count() - before;
        wakes += 1;
        POWER_EINT.clear();
    };

    POWER_EINT.mask();
    POWER_EINT.clear();
    gic.disable(POWER_EINT.gic_irq());
    for (i, pin) in (0..8).map(|n| GPX2.pin(n)).chain((0..8).map(|n| GPX3.pin(n))).enumerate() {
        if masked_before & (1 << i) == 0 {
            Eint::of(pin).unmask();
        }
    }
    for (bank, &saved) in enabled.iter().enumerate().take(banks) {
        gic.enable_mask(bank, saved);
    }
    cpu::restore_irq(irq_was_masked);
    (press, wakes, slept)
}
