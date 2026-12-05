//! How busy each core is: the time it spends asleep, waiting for an event or an interrupt
//! ([`embassy::run`](crate::embassy::run)'s `wfe`, [`irq::wait`](crate::irq::wait)'s `wfi`),
//! counted by the MCT's global counter (its low word: two register reads a sleep). A governor
//! reads [`asleep`] for each core now and then, at least every [`WRAP_S`] seconds; the rest of
//! the time between two readings the core was busy. Interrupts taken after a wake-up count as
//! busy.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::cpu;
use crate::drivers::mct::Mct;
use crate::soc::{self, CPU_COUNT};

/// The counts of [`asleep`] in a microsecond.
pub const COUNTS_PER_US: u32 = soc::MCT_CLOCK_HZ / 1_000_000;

/// How long the counts take to wrap, in seconds.
pub const WRAP_S: u32 = u32::MAX / soc::MCT_CLOCK_HZ;

/// Each core's time asleep, in MCT counts, wrapping (only the core itself adds to its own).
static ASLEEP: [AtomicU32; CPU_COUNT] = [const { AtomicU32::new(0) }; CPU_COUNT];
/// Each core's sleeps since boot, wrapping (only the core itself adds to its own).
static SLEEPS: [AtomicU32; CPU_COUNT] = [const { AtomicU32::new(0) }; CPU_COUNT];

/// Runs `sleep` (a `wfe` or `wfi`), its time counted as this core's asleep. The MCT must run.
#[inline]
pub fn sleeping<R>(sleep: impl FnOnce() -> R) -> R {
    let mct = Mct::new();
    let begin = mct.count_low();
    let r = sleep();
    let slept = mct.count_low().wrapping_sub(begin);
    if let Some(total) = ASLEEP.get(cpu::id()) {
        // (the only writer: a load and a store)
        total.store(total.load(Ordering::Relaxed).wrapping_add(slept), Ordering::Relaxed);
        let count = &SLEEPS[cpu::id()];
        count.store(count.load(Ordering::Relaxed).wrapping_add(1), Ordering::Relaxed);
    }
    r
}

/// Core `core`'s time asleep since boot in MCT counts ([`COUNTS_PER_US`]), wrapping: take the
/// difference of two readings with `wrapping_sub`.
pub fn asleep(core: usize) -> u32 {
    ASLEEP[core].load(Ordering::Relaxed)
}

/// Core `core`'s sleeps since boot, wrapping: how often it woke, with [`asleep`] how long it
/// slept each time.
pub fn sleeps(core: usize) -> u32 {
    SLEEPS[core].load(Ordering::Relaxed)
}
