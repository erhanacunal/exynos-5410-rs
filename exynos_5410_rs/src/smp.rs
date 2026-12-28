//! Starting cores 1-3 of the boot cluster.
//!
//! The order of operations on core 0:
//!
//! 1. [`mmu::enable`](crate::mmu::enable): caches and coherency on core 0;
//! 2. [`start_cpu`] for each core.
//!
//! A started core runs the given function in SVC mode with IRQ and FIQ masked, its own stacks
//! (`link.x`: `__stacks_per_cpu`), VFP on, and the MMU and caches on. It shares all memory
//! coherently with core 0, and calls [`Gic::init_this_cpu`](crate::drivers::gic::Gic::init_this_cpu)
//! itself before it takes interrupts. The vector table and exception handlers are common to all
//! cores: [`cpu::id`] tells a handler where it runs.
//!
//! # How a core is started
//!
//! The secure firmware holds a powered-up Non-secure core in its own pen. The vendor kernel
//! (`mach-exynos/platsmp.c` `exynos_power_up_cpu` and `boot_secondary`, TrustZone case, Exynos
//! 5410 branches) shows its interface, which this follows step by step:
//!
//! 1. power the core up through its PMU configuration register, waiting up to 10 ms for its
//!    status (`platsmp.c:121-140`); the PMU numbers the cores of the two clusters as
//!    [`pmu::core_index`] says;
//! 2. on cluster 1 only, wait for `PMU_SPARE2`, then reset the core through `SWRESET`
//!    (`platsmp.c:142-155`);
//! 3. until the core reports in, for up to a second: write the entry address to the Non-secure
//!    SYSRAM at +0x1C, the same word for every core (`platsmp.c:288`), then `dsb; sev`
//!    (`platsmp.c:224-229`). No SMC and no SGI, unlike the Exynos 4412.
//!
//! # Failure trace
//!
//! A starting core that lacks VFP access or cannot set `ACTLR.SMP` writes `<n>V` or `<n>S` to
//! UART2 and halts; [`start_cpu`] then returns [`StartError::BootTimeout`].

use core::cell::UnsafeCell;
use core::ops::{Deref, DerefMut};
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering};
use core::{hint, ptr};

use crate::drivers::gic::Gic;
use crate::drivers::mct::Mct;
use crate::drivers::pmu;
use crate::{chipid, cpu, mmio, soc};

/// `platsmp.c:288`: where the firmware's pen reads the entry address.
const BOOT_ADDRESS: usize = soc::SYSRAM_NS_BASE + 0x1C;
/// `platsmp.c:128`: "wait max 10 ms until cpu is on".
const POWER_TIMEOUT_US: u64 = 10_000;
/// How long to wait for `PMU_SPARE2` (`platsmp.c:149-150` waits forever).
const SPARE2_TIMEOUT_US: u64 = 100_000;
/// `platsmp.c:203`: one second.
const BOOT_TIMEOUT_US: u64 = 1_000_000;
/// `platsmp.c:234` retries every 10 µs.
const BOOT_RETRY_US: u64 = 10;

const SCTLR_M: u32 = 1;
const ACTLR_SMP: u32 = 1 << 6;

/// Why [`start_cpu`] failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StartError {
    /// There is no such core, or it is core 0.
    InvalidCpu,
    /// Only core 0 may start cores.
    NotCpu0,
    /// The MMU of this core is off, see [`mmu::enable`](crate::mmu::enable).
    MmuOff,
    /// `ACTLR.SMP` is clear on this core, so memory is not coherent.
    NotCoherent,
    /// The core was started before.
    AlreadyOnline,
    /// The core did not power up. Carries its PMU status register.
    PowerTimeout(u32),
    /// `PMU_SPARE2` stayed 0, so the core of cluster 1 was not reset.
    Spare2Timeout,
    /// The core did not report in. See the failure trace in the module documentation.
    BootTimeout,
}

static ENTRIES: [AtomicPtr<()>; soc::CPU_COUNT] = [const { AtomicPtr::new(ptr::null_mut()) }; soc::CPU_COUNT];
static ONLINE: [AtomicBool; soc::CPU_COUNT] = [const { AtomicBool::new(false) }; soc::CPU_COUNT];

unsafe extern "C" {
    fn __exynos_secondary_entry();
}

// Called by `__exynos_secondary_entry`. A `sym` operand keeps the function alive through LTO.
core::arch::global_asm!(
    ".pushsection .text.exynos_secondary_rust, \"ax\", %progbits",
    ".global __exynos_secondary_rust",
    ".type __exynos_secondary_rust, %function",
    "__exynos_secondary_rust:",
    "b {rust}",
    ".size __exynos_secondary_rust, . - __exynos_secondary_rust",
    ".popsection",
    rust = sym secondary_rust,
);

extern "C" fn secondary_rust(cpu: usize) -> ! {
    let entry = ENTRIES[cpu].load(Ordering::Acquire);
    if entry.is_null() {
        // Not started by `start_cpu`: a core that read the shared boot address meanwhile.
        cpu::halt();
    }
    // SAFETY: `start_cpu` stored this from a `fn(usize) -> !` before starting this core, and
    // the Acquire load makes it visible.
    let entry = unsafe { core::mem::transmute::<*mut (), fn(usize) -> !>(entry) };
    ONLINE[cpu].store(true, Ordering::Release);
    entry(cpu)
}

/// Whether a core has reported in. Core 0 always has.
pub fn is_online(cpu: usize) -> bool {
    cpu == 0 || ONLINE.get(cpu).is_some_and(|flag| flag.load(Ordering::Acquire))
}

/// The PMU index of core `cpu` of the cluster this runs on.
pub fn pmu_index(cpu: usize) -> usize {
    pmu::core_index(cpu::cluster(), cpu, chipid::revision())
}

/// The raw PMU status register of core `cpu` of this cluster.
pub fn power_status(cpu: usize) -> u32 {
    pmu::core_power_status(pmu_index(cpu))
}

/// The entry address the firmware's pen would read now, for diagnostics.
pub fn boot_address() -> u32 {
    mmio::read(BOOT_ADDRESS)
}

/// Starts core `cpu` (1 to 3) of the boot cluster at `entry`, which receives the core's number.
/// From core 0 only, after [`mmu::enable`](crate::mmu::enable).
pub fn start_cpu(cpu: usize, entry: fn(usize) -> !) -> Result<(), StartError> {
    if cpu == 0 || cpu >= soc::CPU_COUNT {
        return Err(StartError::InvalidCpu);
    }
    if cpu::id() != 0 {
        return Err(StartError::NotCpu0);
    }
    if cpu::read_sctlr() & SCTLR_M == 0 {
        return Err(StartError::MmuOff);
    }
    if cpu::read_actlr() & ACTLR_SMP == 0 {
        return Err(StartError::NotCoherent);
    }
    if is_online(cpu) {
        return Err(StartError::AlreadyOnline);
    }
    ENTRIES[cpu].store(entry as *mut (), Ordering::Release);
    bring_up(cpu, || is_online(cpu))
}

/// Powers core `cpu` up and points the firmware's pen at `__exynos_secondary_entry` until
/// `arrived` says the core is there.
fn bring_up(cpu: usize, arrived: impl Fn() -> bool) -> Result<(), StartError> {
    let mct = Mct::new();
    mct.start();
    let index = pmu_index(cpu);
    if pmu::core_power_status(index) & pmu::CORE_LOCAL_PWR_EN != pmu::CORE_LOCAL_PWR_EN {
        pmu::core_power_on(index);
        let begin = mct.micros();
        while pmu::core_power_status(index) & pmu::CORE_LOCAL_PWR_EN != pmu::CORE_LOCAL_PWR_EN {
            if mct.micros() - begin > POWER_TIMEOUT_US {
                return Err(StartError::PowerTimeout(pmu::core_power_status(index)));
            }
        }
    }

    if cpu::cluster() != 0 {
        let begin = mct.micros();
        while pmu::spare2() == 0 {
            if mct.micros() - begin > SPARE2_TIMEOUT_US {
                return Err(StartError::Spare2Timeout);
            }
        }
        mct.delay_us(10);
        pmu::reset_core(cpu);
    }

    let begin = mct.micros();
    while mct.micros() - begin < BOOT_TIMEOUT_US {
        mmio::write(BOOT_ADDRESS, __exynos_secondary_entry as *const () as usize as u32);
        cpu::sev();
        if arrived() {
            return Ok(());
        }
        mct.delay_us(BOOT_RETRY_US);
    }
    if arrived() { Ok(()) } else { Err(StartError::BootTimeout) }
}

/// The cores' state words in the Non-secure SYSRAM (`common.c` `REG_CPU_STATE_ADDR`), their
/// boot mode bits (`BOOT_MODE_MASK`) and the mode of a core turned off (`HOTPLUG`).
const CPU_STATE: usize = soc::SYSRAM_NS_BASE + 0x28;
const BOOT_MODE_MASK: u32 = 0x1F;
const HOTPLUG: u32 = 1 << 2;

/// What `__exynos_core_off` saves (startup.s, `CORE_CTX_*`): the ready word, then the registers.
#[repr(C, align(256))]
struct CoreContext {
    ready: AtomicU32,
    registers: UnsafeCell<[u32; 63]>,
}
// SAFETY: each core writes its own context only; the others read `ready`, which is atomic.
unsafe impl Sync for CoreContext {}
const _: () = assert!(size_of::<CoreContext>() == 256);

static CORE_CONTEXTS: [CoreContext; soc::CPU_COUNT] =
    [const { CoreContext { ready: AtomicU32::new(0), registers: UnsafeCell::new([0; 63]) } }; soc::CPU_COUNT];

core::arch::global_asm!(
    ".pushsection .rodata.exynos_core_contexts_addr, \"a\", %progbits",
    ".p2align 2",
    ".global __exynos_core_contexts_addr",
    "__exynos_core_contexts_addr:",
    ".word {contexts}",
    ".popsection",
    contexts = sym CORE_CONTEXTS,
);

unsafe extern "C" {
    fn __exynos_core_off(context: *const CoreContext, configuration: usize);
}

/// Turns the calling core off, keeping what it was doing; returns when core 0 has called
/// [`resume_cpu`] for it. For cores 1-3 of the boot cluster, from an interrupt handler (IRQ
/// and FIQ masked, not in user or system mode).
pub(crate) fn off_this_core() {
    let cpu = cpu::id();
    assert!(cpu != 0 && cpu::cluster() == 0, "only cores 1-3 of the A15 cluster go off");
    let gic = Gic::new();
    let interface = gic.save_this_cpu();
    // Off, so that nothing pending ends the last `wfi`.
    gic.disable_this_cpu();
    let word = CPU_STATE + 4 * cpu;
    let state = mmio::read(word);
    mmio::write(word, (state & !BOOT_MODE_MASK) | HOTPLUG);
    // SAFETY: the context is this core's; the call comes back through `__exynos_core_resume`
    // with the callee-saved and banked registers restored, as a call returns.
    unsafe { __exynos_core_off(&CORE_CONTEXTS[cpu], pmu::core_config(pmu_index(cpu))) };
    mmio::write(word, state);
    gic.restore_this_cpu(&interface);
}

/// Whether core `cpu` has turned itself off ([`off_this_core`]): its power is gone.
pub(crate) fn is_off(cpu: usize) -> bool {
    CORE_CONTEXTS[cpu].ready.load(Ordering::Acquire) != 0 && power_status(cpu) & pmu::CORE_LOCAL_PWR_EN == 0
}

/// Starts a core that turned itself off; it returns from [`off_this_core`]. Nothing to do for
/// one that did not.
pub(crate) fn resume_cpu(cpu: usize) -> Result<(), StartError> {
    let resumed = || CORE_CONTEXTS[cpu].ready.load(Ordering::Acquire) == 0;
    if resumed() { Ok(()) } else { bring_up(cpu, resumed) }
}

/// A lock all cores can share, held with IRQs masked on the holding core, so that an interrupt
/// handler on that core cannot wait for it forever. Waiting spins: hold it briefly.
///
/// It needs the MMU on: exclusive loads and stores only work on Normal memory.
pub struct SpinLock<T> {
    locked: AtomicU32,
    value: UnsafeCell<T>,
}

// SAFETY: `lock` gives one core at a time access to the value, and `T: Send` lets that access
// move between cores.
unsafe impl<T: Send> Sync for SpinLock<T> {}

impl<T> SpinLock<T> {
    /// Creates a lock, unlocked.
    pub const fn new(value: T) -> Self {
        Self { locked: AtomicU32::new(0), value: UnsafeCell::new(value) }
    }

    /// Waits for the lock.
    ///
    /// # Panics
    ///
    /// If the MMU is off on this core, where exclusive access cannot be relied on.
    pub fn lock(&self) -> SpinLockGuard<'_, T> {
        assert!(cpu::read_sctlr() & SCTLR_M != 0, "SpinLock needs the MMU on");
        let irq_was_masked = cpu::mask_irq();
        while self.locked.compare_exchange_weak(0, 1, Ordering::Acquire, Ordering::Relaxed).is_err() {
            hint::spin_loop();
        }
        SpinLockGuard { lock: self, irq_was_masked }
    }
}

/// Access to the value of a [`SpinLock`], which is released on drop.
pub struct SpinLockGuard<'a, T> {
    lock: &'a SpinLock<T>,
    irq_was_masked: bool,
}

impl<T> Deref for SpinLockGuard<'_, T> {
    type Target = T;

    fn deref(&self) -> &T {
        // SAFETY: the guard's existence proves this core holds the lock.
        unsafe { &*self.lock.value.get() }
    }
}

impl<T> DerefMut for SpinLockGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        // SAFETY: as in `deref`, and `&mut self` makes this the only access through the guard.
        unsafe { &mut *self.lock.value.get() }
    }
}

impl<T> Drop for SpinLockGuard<'_, T> {
    fn drop(&mut self) {
        self.lock.locked.store(0, Ordering::Release);
        cpu::restore_irq(self.irq_was_masked);
    }
}
