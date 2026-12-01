//! The Cortex-A7 cluster ("KFC" in the vendor kernel): its power, its clock, and starting its
//! cores from the Cortex-A15 cluster SBOOT runs us on.
//!
//! The vendor kernel runs one cluster at a time (`CONFIG_BL_SWITCHER`) and wakes the other one
//! only to move each core across (`mach-exynos/bL_control.c`, the `!CONFIG_EXYNOS5_CCI` branch
//! this phone's config builds): `exynos_cluster_power_control` powers the cluster's common
//! block (`COMMON_CONFIGURATION`, then `COMMON_STATUS` and `L2_STATUS`), `set_boot_flag` marks
//! the core's slot in the Non-secure SYSRAM as switching, and `exynos_core_power_control`
//! powers the core, which the secure firmware then sends to the address at SYSRAM + 0x18
//! (`REG_SWITCHING_ADDR`). [`start_core`] instead runs the A7 cores beside the A15s, through the
//! secondary cores' pen at SYSRAM + 0x1C as [`smp`](crate::smp) does, after the reset handshake
//! `exynos_power_up_cpu` uses for cluster 1 (the firmware raises `PMU_SPARE2`, we write
//! `SWRESET`); [`Route::Switch`] is the switcher's way, for experiments.
//!
//! # Measured on this phone
//!
//! SBOOT leaves the cluster's common block and L2 powered, its cores off, KPLL at 600 MHz and
//! `vdd_kfc` (BUCK6) at 1.0 V. Cores 1 to 3 arrive in 0.2-0.4 ms (Cortex-A7 r0p2, 600 MHz by
//! their cycle counters). Core 0 never does: by the pen the firmware does not raise
//! `PMU_SPARE2`, and by the switch route it sets its GIC word and then waits, presumably for
//! A15 core 0, whose boot words it shares, to switch out. The firmware also has an idle
//! resume path (`C2_STATE` and the `DIRECTGO` words at SYSRAM + 0x20); core 0 did not take it
//! either. So with the A15s, seven cores can run.
//!
//! # Running beside the A15s
//!
//! This kernel never turns on the CCI's snoops, so the clusters' caches are not coherent with
//! each other. A started A7 core therefore runs with its MMU and data cache off (only the
//! instruction cache on): its loads and stores go straight to DRAM. The A15 side cleans what it
//! hands over ([`start_core`] does it for the entry) and reads what an A7 core writes through
//! the uncached alias ([`mailbox`]). Code on an A7 core must not use the console (its lock
//! lives in the A15s' caches), atomics beyond plain loads and stores (no exclusive monitor on
//! Strongly-ordered memory), or statics the A15s change.

use core::ptr;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering};

use crate::drivers::mct::Mct;
use crate::drivers::pmu;
use crate::{chipid, clock, cpu, mmio, mmu, soc};

/// `EXYNOS_COMMON_CONFIGURATION(n)` (`regs-pmu.h:112-117`), its status 4 above; the L2's
/// status at `EXYNOS_L2_STATUS(n)`, PMU + 0x2604 + 0x80 n.
const fn common_config(index: usize) -> usize {
    soc::PMU_BASE + 0x2500 + 0x80 * index
}
const fn l2_status(index: usize) -> usize {
    soc::PMU_BASE + 0x2604 + 0x80 * index
}
const LOCAL_PWR_EN: u32 = 3;

/// `REG_SWITCHING_ADDR`: where a switching core goes.
const SWITCH_ADDRESS: usize = soc::SYSRAM_NS_BASE + 0x18;
/// The secondary cores' pen (`smp`).
const PEN_ADDRESS: usize = soc::SYSRAM_NS_BASE + 0x1C;
/// `REG_CPU_STATE_ADDR`: a boot mode word per logical core (shared by core n of both
/// clusters).
const CPU_STATE: usize = soc::SYSRAM_NS_BASE + 0x28;
/// `REG_GIC_STATE_ADDR`: what the firmware reports of each core's GIC.
const GIC_STATE: usize = soc::SYSRAM_NS_BASE + 0x38;
/// `SECONDARY_RESET` and `CORE_SWITCH` (`plat/cpu.h:164-168`), and `BOOT_MODE_MASK`.
const SECONDARY_RESET: u32 = 1 << 1;
const CORE_SWITCH: u32 = 1 << 4;
const BOOT_MODE_MASK: u32 = 0x1F;

const KPLL_CON0: usize = soc::CMU_BASE + 0x2_8100;
const CLKSRC_KFC: usize = soc::CMU_BASE + 0x2_8200;
const CLKMUX_STAT_KFC: usize = soc::CMU_BASE + 0x2_8400;
const CLKDIV_KFC0: usize = soc::CMU_BASE + 0x2_8500;

/// The CCI-400's slave interfaces of the A7s (3) and the A15s (4), `bL_check_status`; bits 0-1
/// of their snoop control enable snoops and DVM messages.
const CCI_SNOOP_A7: usize = soc::CCI_BASE + 0x4000;
const CCI_SNOOP_A15: usize = soc::CCI_BASE + 0x5000;

const CLUSTER_TIMEOUT_US: u64 = 10_000;
const CORE_TIMEOUT_US: u64 = 10_000;
const SPARE2_TIMEOUT_US: u64 = 10_000;
const BOOT_TIMEOUT_US: u64 = 1_000_000;
const BOOT_RETRY_US: u64 = 10;

/// How a core finds its way to [`start_core`]'s entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    /// The secondary cores' pen at SYSRAM + 0x1C, written again with `sev` until the core
    /// arrives, as `smp::start_cpu` does. The core's boot mode word reads `SECONDARY_RESET`
    /// meanwhile (core 0's is `RESET`, which SBOOT leaves for the boot core).
    Pen,
    /// As the kernel's switcher: `CORE_SWITCH` in the core's boot mode word and the entry at
    /// SYSRAM + 0x18.
    Switch,
}

/// Why [`start_core`] failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// No such core.
    InvalidCore,
    /// Not called from the A15 cluster, or with the MMU off there (the entry could not be
    /// cleaned to DRAM).
    NotFromA15,
    /// Started before.
    AlreadyOnline,
    /// The cluster's common block or L2 did not report power: its status registers.
    ClusterPowerTimeout {
        /// `COMMON_STATUS`.
        common: u32,
        /// `L2_STATUS`.
        l2: u32,
    },
    /// The core did not report power: its PMU status.
    CorePowerTimeout(u32),
    /// The core did not reach the entry within a second.
    BootTimeout,
}

/// What the cluster looks like.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct State {
    /// `COMMON_CONFIGURATION`, `COMMON_STATUS` and `L2_STATUS` of the A7 cluster.
    pub common: (u32, u32, u32),
    /// The same for the A15 cluster, for comparison.
    pub common_a15: (u32, u32, u32),
    /// Each A7 core's PMU configuration and status.
    pub cores: [(u32, u32); 4],
    /// `KPLL_CON0`, `CLK_SRC_KFC`, `CLK_MUX_STAT_KFC`, `CLK_DIV_KFC0`.
    pub clock: [u32; 4],
    /// The boot mode words (SYSRAM + 0x28).
    pub cpu_state: [u32; 4],
    /// The GIC words (SYSRAM + 0x38).
    pub gic_state: [u32; 4],
    /// SYSRAM + 0x18 and + 0x1C.
    pub switch_and_pen: (u32, u32),
    /// The CCI snoop control of the A7 and A15 interfaces.
    pub cci: (u32, u32),
    /// `PMU_SPARE2`, which the firmware sets once a core of cluster 1 may be reset.
    pub spare2: u32,
}

/// The index of the A7 cluster's common block: MPIDR cluster 1, but the PMU swaps them before
/// chip revision 1.0 (`exynos_cluster_power_control`).
fn common_index() -> usize {
    if chipid::revision() >= chipid::REV_1_0 { 1 } else { 0 }
}

fn read_common(index: usize) -> (u32, u32, u32) {
    (mmio::read(common_config(index)), mmio::read(common_config(index) + 4), mmio::read(l2_status(index)))
}

/// Reads [`State`]. Reading the CCI needs nothing set up.
pub fn state() -> State {
    let kfc = common_index();
    let revision = chipid::revision();
    State {
        common: read_common(kfc),
        common_a15: read_common(1 - kfc),
        cores: core::array::from_fn(|core| {
            let index = pmu::core_index(1, core, revision);
            (pmu::core_power_config(index), pmu::core_power_status(index))
        }),
        clock: [mmio::read(KPLL_CON0), mmio::read(CLKSRC_KFC), mmio::read(CLKMUX_STAT_KFC), mmio::read(CLKDIV_KFC0)],
        cpu_state: core::array::from_fn(|core| mmio::read(CPU_STATE + 4 * core)),
        gic_state: core::array::from_fn(|core| mmio::read(GIC_STATE + 4 * core)),
        switch_and_pen: (mmio::read(SWITCH_ADDRESS), mmio::read(PEN_ADDRESS)),
        cci: (mmio::read(CCI_SNOOP_A7), mmio::read(CCI_SNOOP_A15)),
        spare2: pmu::spare2(),
    }
}

/// `kfcclk` as the registers give it: `mout_cpu_kfc` (KPLL, or MPLL if `CLK_SRC_KFC[16]`;
/// KPLL's FOUT if `[0]`, else the crystal) divided by `CLK_DIV_KFC0[2:0] + 1`. KPLL is a
/// PLL35xx (`exynos5410_kpll_pms_table_CA7`). 0 if KPLL is selected but not locked.
pub fn kfc_hz() -> u32 {
    let src = mmio::read(CLKSRC_KFC);
    let source = if src & (1 << 16) != 0 {
        clock::pll35xx_hz(clock::mpll_con0())
    } else if src & 1 != 0 {
        let con0 = mmio::read(KPLL_CON0);
        if con0 & (1 << 29) == 0 { 0 } else { clock::pll35xx_hz(con0) }
    } else {
        soc::FIN_HZ
    };
    source / ((mmio::read(CLKDIV_KFC0) & 7) + 1)
}

/// Powers the A7 cluster's common block and L2 (`exynos_cluster_power_control(cluster, 1)`).
/// Returns whether it was off.
pub fn power_cluster() -> Result<bool, Error> {
    let index = common_index();
    if mmio::read(common_config(index) + 4) & LOCAL_PWR_EN == LOCAL_PWR_EN {
        return Ok(false);
    }
    mmio::write(common_config(index), LOCAL_PWR_EN);
    let mct = Mct::new();
    mct.start();
    let begin = mct.micros();
    loop {
        let (_, common, l2) = read_common(index);
        if common & l2 & LOCAL_PWR_EN == LOCAL_PWR_EN {
            return Ok(true);
        }
        if mct.micros() - begin > CLUSTER_TIMEOUT_US {
            return Err(Error::ClusterPowerTimeout { common, l2 });
        }
    }
}

/// A 64-byte line of words an A7 core writes and the A15s read.
#[repr(C, align(64))]
pub struct Mailbox {
    words: [AtomicU32; 16],
}

/// A line of entry points the A15s write (and clean) and the A7s read.
#[repr(C, align(64))]
struct Entries([AtomicPtr<()>; 4]);

/// A line of arrival flags the A7s write.
#[repr(C, align(64))]
struct Online([AtomicU32; 4]);

static ENTRIES: Entries = Entries([const { AtomicPtr::new(ptr::null_mut()) }; 4]);
static ONLINE: Online = Online([const { AtomicU32::new(0) }; 4]);
static MAILBOXES: [Mailbox; 4] = [const { Mailbox { words: [const { AtomicU32::new(0) }; 16] } }; 4];

/// Core `core`'s mailbox.
pub fn mailbox(core: usize) -> &'static Mailbox {
    &MAILBOXES[core]
}

impl Mailbox {
    /// On the A7 core: stores word `index` (a plain store, straight to DRAM).
    pub fn write(&self, index: usize, value: u32) {
        self.words[index].store(value, Ordering::Relaxed);
    }

    /// On an A15 core: word `index` from DRAM, through the uncached alias.
    pub fn read(&self, index: usize) -> u32 {
        read_uncached(&self.words[index])
    }

    /// On an A15 core: sets word `index` through the uncached alias, for the A7 core to read.
    pub fn post(&self, index: usize, value: u32) {
        write_uncached(&self.words[index], value);
    }

    /// On the A7 core: word `index` as the A15s posted it.
    pub fn take(&self, index: usize) -> u32 {
        self.words[index].load(Ordering::Relaxed)
    }
}

fn alias(word: &AtomicU32) -> *mut u32 {
    let address = word.as_ptr() as usize;
    mmu::uncached(address).unwrap_or(address) as *mut u32
}

fn read_uncached(word: &AtomicU32) -> u32 {
    // SAFETY: the uncached alias of a static word, mapped by `mmu::enable`; a read of DRAM.
    unsafe { ptr::read_volatile(alias(word)) }
}

fn write_uncached(word: &AtomicU32, value: u32) {
    // SAFETY: as in `read_uncached`; the word is only ever accessed with plain loads and
    // stores, so writing it behind the compiler's back breaks nothing.
    unsafe { ptr::write_volatile(alias(word), value) };
    cpu::dsb();
}

/// Whether A7 core `core` has reached its entry.
pub fn is_online(core: usize) -> bool {
    read_uncached(&ONLINE.0[core]) != 0
}

unsafe extern "C" {
    fn __exynos_kfc_entry();
}

// Called by `__exynos_kfc_entry`; a `sym` operand keeps the function alive through LTO.
core::arch::global_asm!(
    ".pushsection .text.exynos_kfc_rust, \"ax\", %progbits",
    ".global __exynos_kfc_rust",
    ".type __exynos_kfc_rust, %function",
    "__exynos_kfc_rust:",
    "b {rust}",
    ".size __exynos_kfc_rust, . - __exynos_kfc_rust",
    ".popsection",
    rust = sym kfc_rust,
);

extern "C" fn kfc_rust(core: usize) -> ! {
    let entry = ENTRIES.0[core].load(Ordering::Relaxed);
    if entry.is_null() {
        cpu::halt();
    }
    // SAFETY: `start_core` stored this from a `fn(usize) -> !` and cleaned it to DRAM before
    // powering this core.
    let entry = unsafe { core::mem::transmute::<*mut (), fn(usize) -> !>(entry) };
    ONLINE.0[core].store(1, Ordering::Relaxed);
    cpu::dsb();
    entry(core)
}

/// Starts A7 core `core` (0 to 3) at `entry`, from an A15 core with its MMU on: powers the
/// cluster if needed, then the core; as `exynos_power_up_cpu` does for cluster 1, waits for the
/// firmware on it to raise `PMU_SPARE2` and resets the core through `SWRESET`; then waits up
/// to a second for it to arrive. `entry` runs
/// with the MMU and data cache off, IRQ and FIQ masked: see the module documentation.
pub fn start_core(core: usize, entry: fn(usize) -> !, route: Route) -> Result<(), Error> {
    if core >= 4 {
        return Err(Error::InvalidCore);
    }
    if !matches!(cpu::core_type(), cpu::CoreType::CortexA15) || cpu::read_sctlr() & 1 == 0 {
        return Err(Error::NotFromA15);
    }
    if is_online(core) {
        return Err(Error::AlreadyOnline);
    }
    ENTRIES.0[core].store(entry as *mut (), Ordering::Relaxed);
    mmu::clean_dcache_range(ENTRIES.0.as_ptr() as usize, size_of::<Entries>());
    write_uncached(&ONLINE.0[core], 0);
    for word in &MAILBOXES[core].words {
        write_uncached(word, 0);
    }
    power_cluster()?;

    let kfc_entry = __exynos_kfc_entry as *const () as usize as u32;
    let state_word = CPU_STATE + 4 * core;
    let state_before = mmio::read(state_word);
    match route {
        Route::Pen => {
            mmio::write(PEN_ADDRESS, kfc_entry);
            mmio::write(state_word, (state_before & !BOOT_MODE_MASK) | SECONDARY_RESET);
        }
        Route::Switch => {
            mmio::write(SWITCH_ADDRESS, kfc_entry);
            mmio::write(state_word, (state_before & !BOOT_MODE_MASK) | CORE_SWITCH);
        }
    }
    cpu::dsb();

    let mct = Mct::new();
    let index = pmu::core_index(1, core, chipid::revision());
    if pmu::core_power_status(index) & LOCAL_PWR_EN != LOCAL_PWR_EN {
        pmu::core_power_on(index);
        let begin = mct.micros();
        while pmu::core_power_status(index) & LOCAL_PWR_EN != LOCAL_PWR_EN {
            if mct.micros() - begin > CORE_TIMEOUT_US {
                mmio::write(state_word, state_before);
                return Err(Error::CorePowerTimeout(pmu::core_power_status(index)));
            }
        }
    }
    // `exynos_power_up_cpu` for cluster 1: the firmware on the new core raises PMU_SPARE2 and
    // waits for its reset.
    let begin = mct.micros();
    while pmu::spare2() == 0 && mct.micros() - begin < SPARE2_TIMEOUT_US {}
    if pmu::spare2() != 0 {
        mct.delay_us(10);
        pmu::reset_core(core);
    }

    let begin = mct.micros();
    let result = loop {
        if is_online(core) {
            break Ok(());
        }
        if mct.micros() - begin > BOOT_TIMEOUT_US {
            break Err(Error::BootTimeout);
        }
        if route == Route::Pen {
            mmio::write(PEN_ADDRESS, kfc_entry);
        }
        cpu::sev();
        mct.delay_us(BOOT_RETRY_US);
    };
    mmio::write(state_word, state_before);
    result
}

/// Takes A7 core `core`'s power away (`exynos_core_power_control(.., 0)`) and waits up to
/// 10 ms for its status to show it off. For a core that never arrived, sitting in the
/// firmware; a core running our code would lose its state. Returns the PMU status.
pub fn power_off_core(core: usize) -> Result<u32, Error> {
    if core >= 4 {
        return Err(Error::InvalidCore);
    }
    let index = pmu::core_index(1, core, chipid::revision());
    pmu::core_power_off(index);
    write_uncached(&ONLINE.0[core], 0);
    let mct = Mct::new();
    let begin = mct.micros();
    while pmu::core_power_status(index) & LOCAL_PWR_EN != 0 {
        if mct.micros() - begin > CORE_TIMEOUT_US {
            return Err(Error::CorePowerTimeout(pmu::core_power_status(index)));
        }
    }
    Ok(pmu::core_power_status(index))
}
