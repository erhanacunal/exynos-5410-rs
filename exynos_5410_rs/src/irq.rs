//! Interrupt dispatch: a handler per GIC interrupt ID, called from the IRQ exception.
//!
//! [`init`] sets the GIC up (everything the bootloader left on disabled), [`register`] binds a
//! handler to an ID and enables it at the GIC, [`enable`] unmasks IRQs on the core. The
//! crate's default `handle_irq` (see [`exceptions`](crate::exceptions)) calls [`dispatch`],
//! which takes each pending interrupt from the GIC, runs its handler and finishes it.
//!
//! A handler runs in IRQ mode with IRQs masked, on the IRQ stack (8 KiB, `link.x`). It must
//! clear its source before it returns, or a level-sensitive interrupt is taken again at once;
//! longer work belongs in the main loop, signalled through an atomic. An ID with no handler is
//! disabled at the GIC and counted ([`unhandled`]).
//!
//! [`wait`] suspends the core (`wfi`) until the next interrupt, which is how a main loop idles
//! instead of polling.
//!
//! Core 0 only: other cores would need their own CPU interface set up and their own stacks.

use core::arch::asm;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use crate::drivers::gic::Gic;

/// Interrupt IDs with a handler slot, 0-255: every ID the vendor kernel names on this SoC is
/// below 256 (the highest, the MCT local timers, 152-155). IDs above are counted as unhandled.
pub const MAX_IRQS: usize = 256;

/// An interrupt handler. Gets the interrupt ID, so one function can serve several.
pub type Handler = fn(u16);

static HANDLERS: [AtomicUsize; MAX_IRQS] = [const { AtomicUsize::new(0) }; MAX_IRQS];
static COUNTS: [AtomicU32; MAX_IRQS] = [const { AtomicU32::new(0) }; MAX_IRQS];
static UNHANDLED: AtomicU32 = AtomicU32::new(0);
static LAST_UNHANDLED: AtomicU32 = AtomicU32::new(0);
static SPURIOUS: AtomicU32 = AtomicU32::new(0);

/// Handlers that share an ID with another source's ([`register_shared`]): an ID each, and its
/// handler, 0 for none.
const SHARED_SLOTS: usize = 4;
static SHARED_IDS: [AtomicU32; SHARED_SLOTS] = [const { AtomicU32::new(u32::MAX) }; SHARED_SLOTS];
static SHARED: [AtomicUsize; SHARED_SLOTS] = [const { AtomicUsize::new(0) }; SHARED_SLOTS];

/// Sets the GIC up for this core with every interrupt disabled, and closes every source of the
/// interrupt combiner. IRQs stay masked on the core: [`enable`] after registering the handlers.
pub fn init() {
    disable();
    Gic::new().init();
    crate::drivers::combiner::disable_all();
}

/// Binds `handler` to interrupt `id` and enables it at the GIC (routed to this core,
/// level-sensitive for an SPI).
///
/// # Panics
///
/// If `id` is not below [`MAX_IRQS`].
pub fn register(id: u16, handler: Handler) {
    let index = id as usize;
    assert!(index < MAX_IRQS);
    HANDLERS[index].store(handler as usize, Ordering::Release);
    Gic::new().enable(id);
}

/// Binds `handler` to interrupt `id` beside the one [`register`] binds, for an ID several
/// drivers' sources share (EINT16-31's SPI 32): [`dispatch`] runs that one, then this, and
/// each looks at its own sources. Enables the ID at the GIC if it is not yet (routed to this
/// core), else leaves it where it is routed.
///
/// # Panics
///
/// If `id` is not below [`MAX_IRQS`], or the slots for such handlers are all taken.
pub fn register_shared(id: u16, handler: Handler) {
    assert!((id as usize) < MAX_IRQS);
    let slot = (0..SHARED_SLOTS)
        .find(|&i| SHARED_IDS[i].load(Ordering::Acquire) == u32::from(id) && SHARED[i].load(Ordering::Acquire) == handler as usize)
        .or_else(|| (0..SHARED_SLOTS).find(|&i| SHARED_IDS[i].compare_exchange(u32::MAX, u32::from(id), Ordering::AcqRel, Ordering::Acquire).is_ok()))
        .expect("irq: no slot left for a shared handler");
    SHARED[slot].store(handler as usize, Ordering::Release);
    let gic = Gic::new();
    if !gic.is_enabled(id) {
        gic.enable(id);
    }
}

/// Runs the shared handlers bound to `id`; whether there was one.
fn dispatch_shared(id: u16) -> bool {
    let mut any = false;
    for (slot, handler) in SHARED_IDS.iter().zip(&SHARED) {
        if slot.load(Ordering::Acquire) != u32::from(id) {
            continue;
        }
        let handler = handler.load(Ordering::Acquire);
        if handler != 0 {
            // SAFETY: the slot only ever holds 0 or a `Handler` stored by `register_shared`.
            let handler: Handler = unsafe { core::mem::transmute::<usize, Handler>(handler) };
            handler(id);
            any = true;
        }
    }
    any
}

/// Disables interrupt `id` at the GIC and removes its handler.
pub fn unregister(id: u16) {
    Gic::new().disable(id);
    if let Some(slot) = HANDLERS.get(id as usize) {
        slot.store(0, Ordering::Release);
    }
}

/// Unmasks IRQs on this core (`cpsie i`).
pub fn enable() {
    crate::cpu::enable_irq();
}

/// Masks IRQs on this core (`cpsid i`).
pub fn disable() {
    crate::cpu::disable_irq();
}

/// Suspends the core until an interrupt is pending (`wfi`). With IRQs unmasked it is taken
/// before this returns; with them masked, this returns and the interrupt waits.
pub fn wait() {
    // SAFETY: `dsb` and `wfi` only order memory accesses and suspend the core until the next
    // wake-up event.
    crate::load::sleeping(|| unsafe { asm!("dsb", "wfi", options(nostack, preserves_flags)) });
}

/// Runs `f` with IRQs masked, restoring the previous mask after.
pub fn without<R>(f: impl FnOnce() -> R) -> R {
    let was_masked = crate::cpu::mask_irq();
    let result = f();
    crate::cpu::restore_irq(was_masked);
    result
}

/// Takes every pending interrupt from the GIC, runs its handler and finishes it. Called by the
/// default `handle_irq`; an application's own `handle_irq` may call it too.
pub fn dispatch() {
    let gic = Gic::new();
    let mut taken = false;
    while let Some(irq) = gic.acknowledge() {
        taken = true;
        let index = irq.id() as usize;
        let handler = HANDLERS.get(index).map_or(0, |slot| slot.load(Ordering::Acquire));
        if handler != 0 {
            // SAFETY: the slot only ever holds 0 or a `Handler` stored by `register`.
            let handler: Handler = unsafe { core::mem::transmute::<usize, Handler>(handler) };
            handler(irq.id());
        }
        let shared = dispatch_shared(irq.id());
        if handler != 0 || shared {
            if let Some(count) = COUNTS.get(index) {
                count.fetch_add(1, Ordering::Relaxed);
            }
        } else {
            gic.disable(irq.id());
            UNHANDLED.fetch_add(1, Ordering::Relaxed);
            LAST_UNHANDLED.store(irq.id() as u32, Ordering::Relaxed);
        }
        gic.end_of_interrupt(irq);
    }
    if !taken {
        SPURIOUS.fetch_add(1, Ordering::Relaxed);
    }
}

/// How many times interrupt `id`'s handler ran.
pub fn count(id: u16) -> u32 {
    COUNTS.get(id as usize).map_or(0, |c| c.load(Ordering::Relaxed))
}

/// Interrupts taken with no handler (each then disabled), and the last one's ID.
pub fn unhandled() -> (u32, u16) {
    (UNHANDLED.load(Ordering::Relaxed), LAST_UNHANDLED.load(Ordering::Relaxed) as u16)
}

/// IRQ exceptions with nothing pending at the GIC.
pub fn spurious() -> u32 {
    SPURIOUS.load(Ordering::Relaxed)
}
