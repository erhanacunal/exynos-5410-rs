//! Light standby, the way a phone sleeps when its power key is pressed: the screen goes dark,
//! the touch screen, the touch keys and WiFi go off, the other cores stop, the CPU slows down,
//! and core 0 sleeps until the power key is pressed again.
//!
//! [`enter`] does, as [`Options`] asks:
//!
//! 1. parks cores 1-3 that called [`allow_parking`]: each takes [`PARK_SGI`] and waits in
//!    `wfe` inside its handler, IRQs masked, until standby ends, then carries on where it was;
//! 2. turns the touch screen and the touch keys off with their supplies ([`Input::suspend`]);
//! 3. turns the display off with its supplies ([`display::power_off`]);
//! 4. holds the WiFi chip in reset ([`bcm4335::power_off`]): its firmware and the connection
//!    are lost, and the application brings it up and joins again afterwards;
//! 5. moves the A15 cluster to [`STANDBY_MHZ`] ([`cpufreq`]; at its lowest voltage once voltage
//!    scaling is on);
//! 6. sleeps in `wfi` with only the power key's interrupt (GPX2(2), EINT18, on SPI 32) enabled
//!    in the GIC.
//!
//! On a press it undoes them in the reverse order, WiFi apart. [`PowerButton`] tells a short
//! press from a long one while the program runs.
//!
//! The chip stays powered, and DRAM keeps running: this is not suspend to RAM.
//!
//! ```ignore
//! // On each of cores 1-3, once, after Gic::init_this_cpu:
//! standby::allow_parking();
//! // On core 0:
//! let mut button = PowerButton::new();
//! loop {
//!     match button.poll(mct) {
//!         Some(Press::Short) => {
//!             let options =
//!                 Options { screen: Some(screen), input: Some(&mut input), wifi_off: true, park_cores: true };
//!             standby::enter(mct, &mut button, options)?;
//!         }
//!         Some(Press::Long) => pmu::power_off(),
//!         None => {}
//!     }
//! }
//! ```
//!
//! # What is left to the caller
//!
//! The GPU, the A7 cluster, and anything else it started. While core 0 sleeps, IRQs are masked
//! on it and every other interrupt is disabled in the GIC, then enabled again as it was: an
//! interrupt raised meanwhile is taken afterwards. Of the other wake-up pins sharing SPI 32
//! (GPX2, GPX3), all are masked meanwhile. A core that has not called [`allow_parking`], or
//! runs with IRQs masked, is not parked ([`Report::not_parked`]): it keeps running at the
//! slower clock.

use core::sync::atomic::{AtomicBool, Ordering};

use crate::drivers::bcm4335;
use crate::drivers::display;
use crate::drivers::eint::{Eint, Trigger};
use crate::drivers::fimd::Framebuffer;
use crate::drivers::gic::Gic;
use crate::drivers::gpio::{GPX2, GPX3, Pull, keys};
use crate::drivers::mct::Mct;
use crate::drivers::s6e8fa0::aid;
use crate::input::{Input, Started};
use crate::{cpu, cpufreq, irq, smp, soc};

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
/// The software interrupt that parks cores 1-3.
pub const PARK_SGI: u16 = 14;
/// How long a core may take to park or to come back.
const PARK_TIMEOUT_US: u64 = 10_000;

/// Set while the cores are to stay parked.
static PARK: AtomicBool = AtomicBool::new(false);
/// Set by each core while it is parked.
static PARKED: [AtomicBool; soc::CPU_COUNT] = [const { AtomicBool::new(false) }; soc::CPU_COUNT];

/// Lets [`enter`] park the calling core: registers the handler of [`PARK_SGI`], enables it on
/// this core and unmasks IRQs here. Call it once on each of cores 1-3 that should stop during
/// standby, after [`Gic::init_this_cpu`]; the crate's default `handle_irq` dispatches it.
pub fn allow_parking() {
    irq::register(PARK_SGI, on_park);
    cpu::enable_irq();
}

/// Waits, IRQs masked in the IRQ handler, until [`enter`] lets the cores go.
fn on_park(_id: u16) {
    let me = cpu::id();
    PARKED[me].store(true, Ordering::Release);
    while PARK.load(Ordering::Acquire) {
        // SAFETY: waits for an event; `unpark` sends one after clearing `PARK`.
        unsafe { core::arch::asm!("wfe", options(nostack, preserves_flags)) };
    }
    PARKED[me].store(false, Ordering::Release);
}

fn parked_mask() -> u8 {
    (0..soc::CPU_COUNT).filter(|&n| PARKED[n].load(Ordering::Acquire)).fold(0, |mask, n| mask | 1 << n)
}

/// Sends [`PARK_SGI`] to every other online core and waits for each to park. Returns those
/// that did and those that did not, a bit per core.
fn park(mct: Mct) -> (u8, u8) {
    let gic = Gic::new();
    let me = cpu::id();
    let wanted = (0..soc::CPU_COUNT).filter(|&n| n != me && smp::is_online(n)).fold(0u8, |mask, n| mask | 1 << n);
    PARK.store(true, Ordering::Release);
    for core in (0..soc::CPU_COUNT).filter(|&n| wanted & (1 << n) != 0) {
        gic.send_sgi(core, PARK_SGI);
    }
    let start = mct.micros();
    while parked_mask() & wanted != wanted && mct.micros() - start < PARK_TIMEOUT_US {
        core::hint::spin_loop();
    }
    let parked = parked_mask() & wanted;
    (parked, wanted & !parked)
}

/// Lets the parked cores go and waits for them to leave. Returns those still parked.
fn unpark(mct: Mct) -> u8 {
    PARK.store(false, Ordering::Release);
    cpu::dsb();
    cpu::sev();
    let start = mct.micros();
    while parked_mask() != 0 && mct.micros() - start < PARK_TIMEOUT_US {
        core::hint::spin_loop();
    }
    parked_mask()
}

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

/// What [`enter`] turns off. The default turns off nothing but the CPU clock.
#[derive(Default)]
pub struct Options<'a, 'b> {
    /// The display, and what it shows when it comes back. `None` leaves it alone.
    pub screen: Option<Screen<'a>>,
    /// The touch screen and touch keys of this [`Input`], suspended and resumed.
    pub input: Option<&'b mut Input>,
    /// Holds the WiFi chip in reset. It stays so: the application starts it again.
    pub wifi_off: bool,
    /// Parks the other cores that called [`allow_parking`].
    pub park_cores: bool,
}

/// What [`enter`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// The press that ended it.
    pub press: Press,
    /// How long it lasted, in microseconds, everything turned off and on included.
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
    /// How long the touch screen and touch keys took to come back, in microseconds, and how
    /// they came back; `None` without an [`Input`].
    pub input_on: Option<(u64, Started)>,
    /// Whether the WiFi chip was put in reset.
    pub wifi_off: bool,
    /// The cores that parked, a bit each.
    pub parked: u8,
    /// The online cores that did not park within 10 ms: they ran on.
    pub not_parked: u8,
    /// The cores still parked 10 ms after they were let go.
    pub stuck: u8,
}

/// Why [`enter`] could not finish.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Turning the display off failed; everything else was put back, and no standby happened.
    DisplayOff(display::Error),
    /// The display did not come back. Everything else did.
    DisplayOn(display::Error),
    /// The CPU clock could not go back: the A15s stay at the rate this holds, in Hz.
    Restore(cpufreq::Error, u32),
}

/// Goes into standby until the power key is pressed, then comes back, turning off what
/// `options` asks (see the [module documentation](self)). The A15 cluster runs at
/// [`STANDBY_MHZ`] meanwhile once [`cpufreq::init`] has run; otherwise at its rate. Call it
/// on core 0 when a press has been released, as [`PowerButton::poll`] reports a
/// [`Press::Short`]; a key still down ends it at once. A long press ends it too:
/// [`Report::press`] tells, and the caller decides, for example to power off.
pub fn enter(mct: Mct, button: &mut PowerButton, options: Options) -> Result<Report, Error> {
    let Options { screen, mut input, wifi_off, park_cores } = options;
    let start = mct.count();

    let (parked, not_parked) = if park_cores { park(mct) } else { (0, 0) };
    let suspended = input.as_deref_mut().map(Input::suspend);
    if screen.is_some()
        && let Err(error) = display::power_off()
    {
        if let (Some(input), Some(suspended)) = (input, suspended) {
            input.resume(suspended);
        }
        if park_cores {
            unpark(mct);
        }
        return Err(Error::DisplayOff(error));
    }
    if wifi_off {
        bcm4335::power_off();
    }

    let before_hz = cpufreq::arm_hz();
    let before_mhz = (before_hz + 500_000) / 1_000_000;
    let slowed = cpufreq::ceiling_mhz() != 0 && before_mhz != STANDBY_MHZ && cpufreq::set_mhz(STANDBY_MHZ).is_ok();
    let standby_hz = cpufreq::arm_hz();

    let (press, wakes, slept) = wait_press(mct, button);

    let restored = if slowed { cpufreq::set_mhz(cpufreq::floor_level(before_mhz).mhz) } else { Ok(()) };
    let after_hz = cpufreq::arm_hz();

    let mut display_on_us = 0;
    let mut display_on = Ok(());
    if let Some(screen) = screen {
        let on = mct.count();
        display_on = display::power_on(screen.fb, screen.calibration, screen.level);
        display_on_us = (mct.count() - on) / COUNTS_PER_US;
    }
    let input_on = input.zip(suspended).map(|(input, suspended)| {
        let on = mct.count();
        let started = input.resume(suspended);
        ((mct.count() - on) / COUNTS_PER_US, started)
    });
    let stuck = if park_cores { unpark(mct) } else { 0 };

    display_on.map_err(Error::DisplayOn)?;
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
        input_on,
        wifi_off,
        parked,
        not_parked,
        stuck,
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
