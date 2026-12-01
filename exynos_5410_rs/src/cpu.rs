//! Access to the CPU state: status register, CP15 identification, cache, fault and timer
//! registers, and which core of which cluster this is.
//!
//! # Clusters
//!
//! The Exynos 5410 has two clusters of four cores, each with its own L2 cache: Cortex-A15
//! ("EAGLE" in the vendor kernel) and Cortex-A7 ("KFC"). `MPIDR` gives the cluster in
//! affinity level 1 and the core in level 0. The vendor kernel runs one cluster at a time
//! (`CONFIG_BL_SWITCHER`). Measured on a GT-I9500 (chip revision 2.3): SBOOT starts core 0 of
//! MPIDR cluster 0, a Cortex-A15, so the A7s are cluster 1. ([`core_type`] reads the part
//! number rather than rely on that.)

use core::arch::asm;

/// Processor mode, decoded from `CPSR.M`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// User.
    User,
    /// FIQ.
    Fiq,
    /// IRQ.
    Irq,
    /// Supervisor.
    Supervisor,
    /// Monitor (Secure only).
    Monitor,
    /// Abort.
    Abort,
    /// Hypervisor (Non-secure PL2).
    Hyp,
    /// Undefined.
    Undefined,
    /// System.
    System,
    /// A reserved `CPSR.M` encoding, carrying the raw value.
    Unknown(u8),
}

impl Mode {
    /// Decodes the mode field of a CPSR or SPSR value.
    pub const fn from_psr(psr: u32) -> Self {
        match (psr & 0x1F) as u8 {
            0x10 => Self::User,
            0x11 => Self::Fiq,
            0x12 => Self::Irq,
            0x13 => Self::Supervisor,
            0x16 => Self::Monitor,
            0x17 => Self::Abort,
            0x1A => Self::Hyp,
            0x1B => Self::Undefined,
            0x1F => Self::System,
            other => Self::Unknown(other),
        }
    }
}

macro_rules! cp15_read {
    ($(#[$doc:meta])* $name:ident, $crn:literal, $op1:literal, $crm:literal, $op2:literal) => {
        $(#[$doc])*
        #[inline]
        pub fn $name() -> u32 {
            let value: u32;
            // SAFETY: reading this CP15 register at PL1, where all code runs, has no side
            // effects, and is permitted in the Non-secure world.
            unsafe {
                asm!(
                    concat!("mrc p15, ", $op1, ", {}, ", $crn, ", ", $crm, ", ", $op2),
                    out(reg) value,
                    options(nomem, nostack, preserves_flags),
                );
            }
            value
        }
    };
}

cp15_read!(
    /// Main ID register: implementer, part number and revision.
    read_midr, "c0", "0", "c0", "0"
);
cp15_read!(
    /// Cache type register: line sizes of the L1 caches.
    read_ctr, "c0", "0", "c0", "1"
);
cp15_read!(
    /// Multiprocessor affinity register: cluster in bits 15:8, core in bits 7:0.
    read_mpidr, "c0", "0", "c0", "5"
);
cp15_read!(
    /// Processor feature register 1: bits 7:4 Security Extensions, 15:12 Virtualization
    /// Extensions, 19:16 Generic Timer.
    read_id_pfr1, "c0", "0", "c1", "1"
);
cp15_read!(
    /// Cache level ID register.
    read_clidr, "c0", "1", "c0", "1"
);
cp15_read!(
    /// System control register.
    read_sctlr, "c1", "0", "c0", "0"
);
cp15_read!(
    /// Interrupt status register: bit 8 an asynchronous abort pending, 7 an IRQ, 6 an FIQ.
    read_isr, "c12", "0", "c1", "0"
);
cp15_read!(
    /// Auxiliary control register. Bit 6 is `SMP` on both cores of this SoC.
    read_actlr, "c1", "0", "c0", "1"
);
cp15_read!(
    /// Coprocessor access control register.
    read_cpacr, "c1", "0", "c0", "2"
);
cp15_read!(
    /// Non-secure access control register, readable from the Non-secure world: which
    /// coprocessors (bits 10, 11) and whether `ACTLR.SMP` (bit 18, `NS_SMP` on the A15) the
    /// secure firmware lets this world use.
    read_nsacr, "c1", "0", "c1", "2"
);
cp15_read!(
    /// Translation table base register 0.
    read_ttbr0, "c2", "0", "c0", "0"
);
cp15_read!(
    /// Data fault status register.
    read_dfsr, "c5", "0", "c0", "0"
);
cp15_read!(
    /// Instruction fault status register.
    read_ifsr, "c5", "0", "c0", "1"
);
cp15_read!(
    /// Data fault address register.
    read_dfar, "c6", "0", "c0", "0"
);
cp15_read!(
    /// Instruction fault address register.
    read_ifar, "c6", "0", "c0", "2"
);
cp15_read!(
    /// Vector base address register.
    read_vbar, "c12", "0", "c0", "0"
);
cp15_read!(
    /// Frequency the firmware programmed for the generic timer, in Hz; 0 if it did not.
    read_cntfrq, "c14", "0", "c0", "0"
);
cp15_read!(
    /// This core's cycle counter, `PMCCNTR`: see [`start_cycle_counter`].
    read_cycle_counter, "c9", "0", "c13", "0"
);

/// The CCSIDR of a cache, selected through `CSSELR`: `level` from 0, `instruction` for the
/// instruction side of a separate cache.
pub fn read_ccsidr(level: u32, instruction: bool) -> u32 {
    let value: u32;
    // SAFETY: CSSELR only selects which cache CCSIDR describes; the maintenance code in
    // startup.s sets it itself before each use, and resets it to 0 after. Both at PL1.
    unsafe {
        asm!(
            "mcr p15, 2, {sel}, c0, c0, 0",
            "isb",
            "mrc p15, 1, {out}, c0, c0, 0",
            "mcr p15, 2, {zero}, c0, c0, 0",
            "isb",
            sel = in(reg) (level << 1) | instruction as u32,
            zero = in(reg) 0u32,
            out = lateout(reg) value,
            options(nomem, nostack, preserves_flags),
        );
    }
    value
}

/// The geometry of one cache, decoded from its CCSIDR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CacheGeometry {
    /// Bytes in a line.
    pub line: u32,
    /// Ways.
    pub ways: u32,
    /// Sets.
    pub sets: u32,
}

impl CacheGeometry {
    /// Decodes a CCSIDR value (ARMv7-A ARM B4.1.19).
    pub const fn from_ccsidr(ccsidr: u32) -> Self {
        Self {
            line: 16 << (ccsidr & 7),
            ways: ((ccsidr >> 3) & 0x3FF) + 1,
            sets: ((ccsidr >> 13) & 0x7FFF) + 1,
        }
    }

    /// Size of the cache in bytes.
    pub const fn size(&self) -> u32 {
        self.line * self.ways * self.sets
    }
}

/// The smallest data cache line of any level, from CTR.DminLine: the granule of cache
/// maintenance by address. 64 bytes on both the Cortex-A15 and the Cortex-A7.
pub fn dcache_line() -> usize {
    4 << ((read_ctr() >> 16) & 0xF)
}

/// Reads the 64-bit physical count of the generic timer, `CNTPCT`. Only meaningful if the
/// firmware runs it, see [`read_cntfrq`].
pub fn read_cntpct() -> u64 {
    let (low, high): (u32, u32);
    // SAFETY: reading CNTPCT has no side effects; the `isb` keeps it from being read early.
    // Readable at Non-secure PL1 unless CNTHCTL.PL1PCTEN is clear, which a firmware that
    // does not run a hypervisor leaves at its reset value, set.
    unsafe {
        asm!(
            "isb",
            "mrrc p15, 0, {low}, {high}, c14",
            low = out(reg) low,
            high = out(reg) high,
            options(nomem, nostack, preserves_flags),
        );
    }
    (u64::from(high) << 32) | u64::from(low)
}

/// This core's number within its cluster, 0 to 3: `MPIDR` affinity level 0, as the vendor
/// kernel's `headsmp.S` uses it.
#[inline]
pub fn id() -> usize {
    (read_mpidr() & 0xFF) as usize
}

/// This core's cluster, 0 or 1: `MPIDR` affinity level 1 (`platsmp.c:111`).
#[inline]
pub fn cluster() -> usize {
    ((read_mpidr() >> 8) & 0xF) as usize
}

/// The kind of core, from the part number in `MIDR`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CoreType {
    /// ARM Cortex-A15, part 0xC0F: the big cluster.
    CortexA15,
    /// ARM Cortex-A7, part 0xC07: the LITTLE cluster.
    CortexA7,
    /// Anything else, with its `MIDR`.
    Other(u32),
}

/// The kind of this core.
pub fn core_type() -> CoreType {
    let midr = read_midr();
    match (midr >> 24, (midr >> 4) & 0xFFF) {
        (0x41, 0xC0F) => CoreType::CortexA15,
        (0x41, 0xC07) => CoreType::CortexA7,
        _ => CoreType::Other(midr),
    }
}

/// Revision of this core as `(variant, revision)`: `r<variant>p<revision>`.
pub fn revision() -> (u32, u32) {
    let midr = read_midr();
    ((midr >> 20) & 0xF, midr & 0xF)
}

unsafe extern "C" {
    /// Written once by `_start` before `main`, see startup.s.
    static __exynos_entry_cpsr: u32;
}

/// The CPSR the bootloader started the image in, before `_start` switched to SVC with
/// interrupts masked. Tells the entry mode ([`Mode::from_psr`]): SVC, or HYP.
pub fn entry_cpsr() -> u32 {
    // SAFETY: `_start` wrote it before any Rust ran, and nothing writes it again.
    unsafe { core::ptr::read_volatile(&raw const __exynos_entry_cpsr) }
}

/// Masks IRQ on this core and returns whether it was already masked, for [`restore_irq`].
#[inline]
pub fn mask_irq() -> bool {
    let was_masked = read_cpsr() & CPSR_I != 0;
    disable_irq();
    was_masked
}

/// Undoes [`mask_irq`].
#[inline]
pub fn restore_irq(was_masked: bool) {
    if !was_masked {
        enable_irq();
    }
}

/// `CPSR.I`.
const CPSR_I: u32 = 1 << 7;

/// Reads the current program status register.
#[inline]
pub fn read_cpsr() -> u32 {
    let value: u32;
    // SAFETY: `mrs` from CPSR has no side effects.
    unsafe {
        asm!("mrs {}, cpsr", out(reg) value, options(nomem, nostack, preserves_flags));
    }
    value
}

/// Unmasks IRQ on this core. The handler for it must be ready.
#[inline]
pub fn enable_irq() {
    // SAFETY: changes only CPSR.I. Not `nomem`: interrupt handlers may touch memory, so the
    // compiler must not move memory accesses across this point.
    unsafe {
        asm!("cpsie i", options(nostack, preserves_flags));
    }
}

/// Masks IRQ on this core.
#[inline]
pub fn disable_irq() {
    // SAFETY: changes only CPSR.I. Not `nomem`, as in `enable_irq`.
    unsafe {
        asm!("cpsid i", options(nostack, preserves_flags));
    }
}

/// Unmasks asynchronous (imprecise) aborts, which `_start` leaves masked: a bus error from a
/// buffered write is then reported as a data abort.
#[inline]
pub fn enable_async_abort() {
    // SAFETY: changes only CPSR.A.
    unsafe {
        asm!("cpsie a", options(nostack, preserves_flags));
    }
}

/// Signals an event to all cores, waking those in `wfe`.
#[inline]
pub fn sev() {
    // SAFETY: `dsb` orders earlier stores before the event; `sev` has no other effect.
    unsafe {
        asm!("dsb", "sev", options(nostack, preserves_flags));
    }
}

/// A full-system data synchronization barrier (`dsb sy`): earlier memory accesses complete
/// before anything after it.
#[inline]
pub fn dsb() {
    // SAFETY: a barrier; it changes no state.
    unsafe {
        asm!("dsb", options(nostack, preserves_flags));
    }
}

/// Waits for an event (`wfe`): until a [`sev`] from another core, an interrupt, or a spurious
/// wake-up, so callers check their condition again. The core idles meanwhile.
#[inline]
pub fn wfe() {
    // SAFETY: `wfe` only suspends this core until the next event; it touches no memory.
    unsafe {
        asm!("wfe", options(nomem, nostack, preserves_flags));
    }
}

/// Masks IRQ and FIQ, then waits for interrupts forever.
pub fn halt() -> ! {
    // SAFETY: masking interrupts touches only CPSR.I/F; nothing here relies on them.
    unsafe {
        asm!("cpsid if", options(nomem, nostack, preserves_flags));
    }
    loop {
        // SAFETY: `wfi` only suspends the core until the next wake-up event.
        unsafe {
            asm!("wfi", options(nomem, nostack, preserves_flags));
        }
    }
}

/// Starts this core's cycle counter, `PMCCNTR`, from 0, counting every cycle of the core
/// clock: `PMCR.E` and `PMCR.C`, `PMCR.D` clear, then `PMCNTENSET.C` (ARMv7-A ARM
/// B4.1.117-118). Each core has its own.
pub fn start_cycle_counter() {
    // SAFETY: writes to the PMU's control registers at PL1 only start and reset its counters.
    unsafe {
        asm!(
            "mcr p15, 0, {pmcr}, c9, c12, 0",
            "mcr p15, 0, {enable}, c9, c12, 1",
            "isb",
            pmcr = in(reg) 0b101u32,
            enable = in(reg) 1u32 << 31,
            options(nomem, nostack, preserves_flags),
        );
    }
}
