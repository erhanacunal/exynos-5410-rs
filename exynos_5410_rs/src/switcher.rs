//! Moving a running core to the other cluster, A15 core n to A7 core n and back, as the vendor
//! kernel's switcher does (`arch/arm/common/bL_switcher.c`, and the platform side in
//! `mach-exynos/bL_control.c`'s branch without the CCI, which this phone's kernel builds).
//!
//! [`switch_cluster`] is called on the core to move, and returns on its counterpart:
//!
//! 1. `SMC_CMD_SAVE(OP_TYPE_CORE, SMC_POWERSTATE_SWITCH)`: the firmware saves this core's
//!    secure context for the counterpart (`bL_power_up`).
//! 2. The other cluster's common block powered, the core's boot mode `CORE_SWITCH |
//!    WAIT_FOR_OB_L2FLUSH` (the kernel's `SWITCH` without CCI) and `__exynos_switch_entry` at
//!    SYSRAM + 0x18, the counterpart powered; once its firmware sets the GIC word to 1, it is
//!    cleared.
//! 3. The SPIs routed to this core's GIC interface go to the counterpart's
//!    (`gic_migrate_target`).
//! 4. This core saves what a function call must keep (sp, lr, r4-r11, d8-d15, FPSCR), moves
//!    to a stack of its own, takes its PMU power away, turns its data cache off, cleans and
//!    invalidates every level, and calls `SMC_CMD_SHUTDOWN` (`OP_TYPE_CLUSTER` if it is the
//!    last core of its cluster with power, as `bL_power_down` decides), which does not return.
//! 5. The firmware, told to wait for that flush, lets the counterpart go to
//!    `__exynos_switch_entry`: vectors, mode stacks, VFP, its cluster's caches invalidated, the
//!    MMU on over the shared table, the context restored, and `switch_cluster` returns there.
//! 6. There, as `bL_inbound_setup`: the boot mode put back, the GIC interface set up, and a
//!    wait for the old core's power to go.
//!
//! The clusters' caches are not coherent with each other, so a switch is safe only with no
//! other core running cached code on either cluster: the vendor kernel switches every core at
//! once. Here only one core is supported: the others of both clusters must be off
//! ([`Error::OtherCoresOn`] otherwise). IRQs are masked across the switch; GIC
//! interrupts routed to this core follow it, its banked ones (SGIs, PPIs) are cleared.

use core::arch::global_asm;
use core::cell::UnsafeCell;
use core::ptr;

use crate::drivers::gic::{self, Gic};
use crate::drivers::mct::Mct;
use crate::drivers::pmu;
use crate::{chipid, cpu, kfc, mmio, mmu, smc, soc};

const SWITCH_ADDRESS: usize = soc::SYSRAM_NS_BASE + 0x18;
const CPU_STATE: usize = soc::SYSRAM_NS_BASE + 0x28;
const GIC_STATE: usize = soc::SYSRAM_NS_BASE + 0x38;
const BOOT_MODE_MASK: u32 = 0x1F;
/// `SWITCH` without CCI: `CORE_SWITCH | WAIT_FOR_OB_L2FLUSH`.
const SWITCH: u32 = (1 << 4) | (1 << 5);
const GIC_ENABLE_STATUS: u32 = 1;
const SMC_CMD_SAVE: u32 = -6i32 as u32;
const SMC_CMD_SHUTDOWN: u32 = -7i32 as u32;
const OP_TYPE_CORE: u32 = 0;
const OP_TYPE_CLUSTER: u32 = 1;
const SMC_POWERSTATE_SWITCH: u32 = 2;
const LOCAL_PWR_EN: u32 = 3;
const SCTLR_C: u32 = 1 << 2;
/// `SWITCH_READY_MAGIC` in `startup.s`.
const READY_MAGIC: u32 = 0x5357;
const GIC_FLAG_TIMEOUT_US: u64 = 10_000;
const OUTBOUND_OFF_TIMEOUT_US: u64 = 10_000;
const ISOLATED_STACK_BYTES: usize = 2048;

/// What a logical core keeps across a switch; the layout of `SWITCH_CTX_*` in `startup.s`.
#[repr(C, align(128))]
struct Context {
    sp: u32,
    lr: u32,
    r4_r11: [u32; 8],
    d8_d15: [u64; 8],
    fpscr: u32,
    ready: u32,
}

struct Contexts(UnsafeCell<[Context; 4]>);
// SAFETY: core n only touches context n, and only while it switches.
unsafe impl Sync for Contexts {}

static CONTEXTS: Contexts = Contexts(UnsafeCell::new(
    [const { Context { sp: 0, lr: 0, r4_r11: [0; 8], d8_d15: [0; 8], fpscr: 0, ready: 0 } }; 4],
));

#[repr(C, align(64))]
struct IsolatedStacks(UnsafeCell<[[u8; ISOLATED_STACK_BYTES]; 8]>);
// SAFETY: stack 4 × cluster + n is used by that core alone, as it leaves.
unsafe impl Sync for IsolatedStacks {}

/// What an outbound core reports if `SMC_CMD_SHUTDOWN` returns: a flag, then the answer.
/// Written and read through the uncached alias only (the writer has its caches off by then).
#[repr(C, align(64))]
struct Refused(UnsafeCell<[u32; 6]>);
// SAFETY: written by one outbound core, read by its counterpart, both uncached.
unsafe impl Sync for Refused {}
static REFUSED: Refused = Refused(UnsafeCell::new([0; 6]));

fn refused_word(index: usize) -> *mut u32 {
    let address = REFUSED.0.get() as usize + 4 * index;
    mmu::uncached(address).unwrap_or(address) as *mut u32
}

/// The stacks an outbound core finishes on, one per physical core, so that what it writes
/// after saving its context never lands where the inbound core continues.
static ISOLATED_STACKS: IsolatedStacks = IsolatedStacks(UnsafeCell::new([[0; ISOLATED_STACK_BYTES]; 8]));

global_asm!(
    ".pushsection .rodata.exynos_switch_contexts_addr, \"a\", %progbits",
    ".p2align 2",
    ".global __exynos_switch_contexts_addr",
    "__exynos_switch_contexts_addr:",
    ".word {contexts}",
    ".popsection",
    contexts = sym CONTEXTS,
);

unsafe extern "C" {
    fn __exynos_switch_entry();
    fn __exynos_switch_suspend(context: *mut Context, finish: extern "C" fn(*mut Context) -> !, stack: usize) -> u32;
    fn __exynos_dcache_flush_all();
}

/// Why a switch did not happen. The core is still where it was.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The MMU is off on this core.
    MmuOff,
    /// Another core of either cluster has power.
    OtherCoresOn,
    /// An asynchronous abort is pending on this core (`ISR.A`): it would wake the core from
    /// the firmware's last `wfi`, so it could not power off.
    AbortPending,
    /// The other cluster did not power up.
    Cluster(kfc::Error),
    /// The counterpart's firmware did not set its GIC word within 10 ms: the counterpart was
    /// powered off again.
    NoGicFlag(u32),
}

/// What [`switch_cluster`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Switch {
    /// The cluster this core was on.
    pub from: usize,
    /// `SMC_CMD_SAVE`'s answer.
    pub save: u32,
    /// From the counterpart's power-on to its GIC word, µs.
    pub gic_us: u64,
    /// From the start to the return on the counterpart, µs.
    pub total_us: u64,
    /// From the return to the old core's power being off, µs; `None` if not within 10 ms.
    pub outbound_off_us: Option<u64>,
    /// The old core's PMU status at the end.
    pub outbound_status: u32,
    /// `SMC_CMD_SHUTDOWN`'s answer if it returned on the old core (which then halts in `wfi`).
    pub shutdown_returned: Option<u32>,
    /// What the old core saw then: `ISR` (bits 8 A, 7 I, 6 F pending), `GICC_HPPIR`, the first
    /// interrupt ID pending at the GIC in its view (1023 none), and `GICC_CTLR`.
    pub wake: [u32; 4],
}

fn pmu_index(cluster: usize, core: usize) -> usize {
    pmu::core_index(cluster, core, chipid::revision())
}

fn powered(cluster: usize, core: usize) -> bool {
    pmu::core_power_status(pmu_index(cluster, core)) & LOCAL_PWR_EN != 0
}

/// Moves this core to the other cluster; see the module documentation. Returns on the other
/// cluster, or with an error on this one.
pub fn switch_cluster() -> Result<Switch, Error> {
    if !mmu::is_enabled() {
        return Err(Error::MmuOff);
    }
    let core = cpu::id();
    let from = cpu::cluster();
    let to = from ^ 1;
    let others_on = (0..2).any(|cluster| (0..4).any(|n| (cluster, n) != (from, core) && powered(cluster, n)));
    if others_on {
        return Err(Error::OtherCoresOn);
    }
    if cpu::read_isr() & (1 << 8) != 0 {
        return Err(Error::AbortPending);
    }
    let mct = Mct::new();
    mct.start();
    let begin = mct.micros();
    let irq_was_masked = cpu::mask_irq();

    // SAFETY: the kernel's call before powering an inbound core (`bL_power_up`).
    let save = unsafe { smc::call(SMC_CMD_SAVE, [OP_TYPE_CORE, SMC_POWERSTATE_SWITCH, 0]) };
    if let Err(error) = kfc::power_cluster_of(to) {
        cpu::restore_irq(irq_was_masked);
        return Err(Error::Cluster(error));
    }
    let state_word = CPU_STATE + 4 * core;
    let gic_word = GIC_STATE + 4 * core;
    let state_before = mmio::read(state_word);
    mmio::write(SWITCH_ADDRESS, __exynos_switch_entry as *const () as usize as u32);
    mmio::write(state_word, (state_before & !BOOT_MODE_MASK) | SWITCH);
    cpu::dsb();
    let inbound = pmu_index(to, core);
    let power_on = mct.micros();
    pmu::core_power_on(inbound);
    let gic_us = loop {
        let flag = mmio::read(gic_word);
        let waited = mct.micros() - power_on;
        if flag == GIC_ENABLE_STATUS {
            mmio::write(gic_word, 0);
            break waited;
        }
        if waited > GIC_FLAG_TIMEOUT_US {
            pmu::core_power_off(inbound);
            mmio::write(state_word, state_before);
            cpu::restore_irq(irq_was_masked);
            return Err(Error::NoGicFlag(flag));
        }
    };
    Gic::new().migrate_targets(4 * from + core, 4 * to + core);
    // SAFETY: the uncached alias of a static of this module's.
    unsafe { ptr::write_volatile(refused_word(0), 0) };

    // SAFETY: context `core` is this logical core's, untouched by anyone else. The isolated
    // stack is this physical core's. `outbound_finish` never returns; the call comes back
    // only on the counterpart, through `__exynos_switch_entry`, with the callee-saved state
    // restored, as a function call would.
    unsafe {
        let context = &raw mut (*CONTEXTS.0.get())[core];
        (*context).ready = 0;
        let stacks = ISOLATED_STACKS.0.get() as usize;
        let stack_top = stacks + (4 * from + core + 1) * ISOLATED_STACK_BYTES;
        __exynos_switch_suspend(context, outbound_finish, stack_top);
    }

    // On the counterpart now: `bL_inbound_setup`.
    let total_us = mct.micros() - begin;
    mmio::write(state_word, state_before);
    Gic::new().init_this_cpu();
    let outbound = pmu_index(from, core);
    let off_begin = mct.micros();
    let mut outbound_off_us = None;
    while mct.micros() - off_begin <= OUTBOUND_OFF_TIMEOUT_US {
        if pmu::core_power_status(outbound) & LOCAL_PWR_EN == 0 {
            outbound_off_us = Some(mct.micros() - off_begin);
            break;
        }
    }
    // SAFETY: as above.
    let shutdown_returned =
        unsafe { (ptr::read_volatile(refused_word(0)) != 0).then(|| ptr::read_volatile(refused_word(1))) };
    // SAFETY: as above.
    let wake = core::array::from_fn(|index| unsafe { ptr::read_volatile(refused_word(2 + index)) });
    cpu::restore_irq(irq_was_masked);
    Ok(Switch {
        from,
        save,
        gic_us,
        total_us,
        outbound_off_us,
        outbound_status: pmu::core_power_status(outbound),
        shutdown_returned,
        wake,
    })
}

/// The outbound core's last steps, on its isolated stack (`bL_do_switch`, `bL_power_down`).
extern "C" fn outbound_finish(context: *mut Context) -> ! {
    let core = cpu::id();
    let cluster = cpu::cluster();
    // SAFETY: this core's context; written back to DRAM by the flush below.
    unsafe { (*context).ready = READY_MAGIC };
    pmu::core_power_off(pmu_index(cluster, core));
    // Nothing may wake the core from the firmware's last `wfi`.
    Gic::new().disable_this_cpu();
    let last = (0..4).all(|n| n == core || !powered(cluster, n));
    // SAFETY: SCTLR.C off, then every level of this cluster's data caches cleaned and
    // invalidated: from here on this core writes straight to DRAM, and everything it wrote
    // before is there for the counterpart. Nothing else uses these caches. The flush keeps to
    // registers, saving what it clobbers.
    unsafe {
        core::arch::asm!(
            "mrc p15, 0, {t}, c1, c0, 0",
            "bic {t}, {t}, #{c}",
            "mcr p15, 0, {t}, c1, c0, 0",
            "isb",
            t = out(reg) _,
            c = const SCTLR_C,
            options(nostack, preserves_flags),
        );
        core::arch::asm!(
            "push {{r4-r11}}",
            "bl {flush}",
            "pop {{r4-r11}}",
            flush = sym __exynos_dcache_flush_all,
            out("r0") _, out("r1") _, out("r2") _, out("r3") _, out("r12") _, out("lr") _,
        );
    }
    let op_type = if last { OP_TYPE_CLUSTER } else { OP_TYPE_CORE };
    // SAFETY: `bL_power_down`'s call; the firmware turns this core off and does not return.
    let answer = unsafe { smc::call(SMC_CMD_SHUTDOWN, [op_type, SMC_POWERSTATE_SWITCH, 0]) };
    // Not dead: the firmware came back. The counterpart may run already, so this core must not
    // go back. Say so, to the counterpart and on the UART, and stop.
    // SAFETY: the uncached alias of a static of this module's.
    let isr: u32;
    // SAFETY: reads ISR.
    unsafe { core::arch::asm!("mrc p15, 0, {}, c12, c1, 0", out(reg) isr, options(nomem, nostack)) };
    let gic = Gic::new();
    let pending = (0..gic.lines() as u16).find(|&id| gic.state(id).0).map_or(1023, u32::from);
    let wake = [isr, gic.highest_pending_raw(), pending, gic.cpu_control()];
    // SAFETY: the uncached alias of a static of this module's.
    unsafe {
        ptr::write_volatile(refused_word(1), answer);
        for (index, value) in wake.into_iter().enumerate() {
            ptr::write_volatile(refused_word(2 + index), value);
        }
        ptr::write_volatile(refused_word(0), 1);
    }
    let utxh = soc::UART2_BASE + 0x20;
    for byte in [b'0' + core as u8, b'Z'] {
        mmio::write(utxh, u32::from(byte));
    }
    cpu::halt()
}

/// The GIC interface of this core, for reports.
pub fn gic_interface() -> usize {
    gic::cpu_interface()
}
