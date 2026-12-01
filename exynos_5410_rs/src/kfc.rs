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
//! their cycle counters). Core 0 does not by [`start_core`]: by the pen the firmware does not
//! raise `PMU_SPARE2`, and by the switch route alone it sets its GIC word and waits. With the
//! kernel's whole hand-over ([`probe_switch`]: `SMC_CMD_SAVE` from A15 core 0 first, the GIC
//! word waited for and cleared) it arrives in 0.2 ms, so all eight cores can run. With
//! `WAIT_FOR_OB_L2FLUSH` in its boot mode, as the kernel without CCI writes it, the firmware
//! keeps it waiting for the A15 side's flush and restarts the phone about a second later.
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
/// `WAIT_FOR_OB_L2FLUSH`: part of `SWITCH` when the kernel is built without the CCI.
const WAIT_FOR_OB_L2FLUSH: u32 = 1 << 5;
const BOOT_MODE_MASK: u32 = 0x1F;
/// `GIC_ENABLE_STATUS`: the firmware's GIC word once the inbound core is set up.
const GIC_ENABLE_STATUS: u32 = 1;
/// `SMC_CMD_SAVE`, `OP_TYPE_CORE`, `SMC_POWERSTATE_SWITCH` (`mach/smc.h`).
const SMC_CMD_SAVE: u32 = -6i32 as u32;
const OP_TYPE_CORE: u32 = 0;
const SMC_POWERSTATE_SWITCH: u32 = 2;
const GIC_FLAG_TIMEOUT_US: u64 = 10_000;

const KPLL_CON0: usize = soc::CMU_BASE + 0x2_8100;
const CLKSRC_KFC: usize = soc::CMU_BASE + 0x2_8200;
const CLKMUX_STAT_KFC: usize = soc::CMU_BASE + 0x2_8400;
const CLKDIV_KFC0: usize = soc::CMU_BASE + 0x2_8500;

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
    /// `PMU_SPARE2`, which the firmware sets once a core of cluster 1 may be reset.
    pub spare2: u32,
}

/// The index of the A7 cluster's common block: MPIDR cluster 1, but the PMU swaps them before
/// chip revision 1.0 (`exynos_cluster_power_control`).
fn common_index() -> usize {
    common_index_of(1)
}

fn read_common(index: usize) -> (u32, u32, u32) {
    (mmio::read(common_config(index)), mmio::read(common_config(index) + 4), mmio::read(l2_status(index)))
}

/// Reads [`State`]. Not the CCI's snoop controls (`bL_check_status` reads them at CCI + 0x4000
/// and + 0x5000): the Non-secure side cannot. From an A7 core the read takes an external
/// abort; from an A15 it returns 0 and leaves an asynchronous abort pending, which then wakes
/// the core from every `wfi` (so it can neither idle nor be powered off).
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
    power_cluster_of(1)
}

/// The common block's PMU index of MPIDR cluster `cluster`: swapped before revision 1.0.
fn common_index_of(cluster: usize) -> usize {
    if chipid::revision() >= chipid::REV_1_0 { cluster } else { 1 - cluster }
}

/// Whether MPIDR cluster `cluster`'s common block is powered.
pub fn cluster_powered(cluster: usize) -> bool {
    mmio::read(common_config(common_index_of(cluster)) + 4) & LOCAL_PWR_EN == LOCAL_PWR_EN
}

/// Powers MPIDR cluster `cluster`'s common block and L2, waiting up to 10 ms. Returns whether
/// it was off.
pub fn power_cluster_of(cluster: usize) -> Result<bool, Error> {
    let index = common_index_of(cluster);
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

/// What [`probe_switch`] saw.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SwitchProbe {
    /// `SMC_CMD_SAVE`'s answer in `r0`.
    pub save: u32,
    /// The boot mode word written.
    pub mode: u32,
    /// How long the firmware took to set the core's GIC word to 1, in µs, if it did within
    /// 10 ms.
    pub gic_us: Option<u64>,
    /// The GIC word last read.
    pub gic_word: u32,
    /// Whether and when the core reached the entry.
    pub arrived: Result<u64, Error>,
    /// The core's PMU status at the end.
    pub power: u32,
}

/// The first half of the kernel's switch for A7 core `core` (`bL_power_up`), with A15 core
/// `core` staying up: `SMC_CMD_SAVE(OP_TYPE_CORE, SMC_POWERSTATE_SWITCH)` from this core, the
/// boot mode `CORE_SWITCH` (with `WAIT_FOR_OB_L2FLUSH` if `l2_flag`, as the kernel without CCI
/// writes it) and the entry at SYSRAM + 0x18, the core powered, its GIC word waited for and
/// cleared; then up to a second for the core to reach `entry`. An experiment: what the
/// firmware does next without the outbound core's `SMC_CMD_SHUTDOWN` is unknown. Call it on
/// A15 core `core`.
pub fn probe_switch(core: usize, entry: fn(usize) -> !, l2_flag: bool) -> SwitchProbe {
    let mut probe =
        SwitchProbe { save: 0, mode: 0, gic_us: None, gic_word: 0, arrived: Err(Error::BootTimeout), power: 0 };
    if core >= 4 {
        probe.arrived = Err(Error::InvalidCore);
        return probe;
    }
    if !matches!(cpu::core_type(), cpu::CoreType::CortexA15) || cpu::read_sctlr() & 1 == 0 {
        probe.arrived = Err(Error::NotFromA15);
        return probe;
    }
    ENTRIES.0[core].store(entry as *mut (), Ordering::Relaxed);
    mmu::clean_dcache_range(ENTRIES.0.as_ptr() as usize, size_of::<Entries>());
    write_uncached(&ONLINE.0[core], 0);
    for word in &MAILBOXES[core].words {
        write_uncached(word, 0);
    }
    if let Err(error) = power_cluster() {
        probe.arrived = Err(error);
        return probe;
    }

    // SAFETY: the kernel's call before powering an inbound core; it saves this core's secure
    // context for the counterpart and returns.
    probe.save = unsafe { crate::smc::call(SMC_CMD_SAVE, [OP_TYPE_CORE, SMC_POWERSTATE_SWITCH, 0]) };
    let kfc_entry = __exynos_kfc_entry as *const () as usize as u32;
    let state_word = CPU_STATE + 4 * core;
    let gic_word = GIC_STATE + 4 * core;
    let state_before = mmio::read(state_word);
    probe.mode = (state_before & !BOOT_MODE_MASK) | CORE_SWITCH | if l2_flag { WAIT_FOR_OB_L2FLUSH } else { 0 };
    mmio::write(SWITCH_ADDRESS, kfc_entry);
    mmio::write(state_word, probe.mode);
    cpu::dsb();

    let mct = Mct::new();
    mct.start();
    let index = pmu::core_index(1, core, chipid::revision());
    let begin = mct.micros();
    pmu::core_power_on(index);
    loop {
        probe.gic_word = mmio::read(gic_word);
        if probe.gic_word == GIC_ENABLE_STATUS {
            probe.gic_us = Some(mct.micros() - begin);
            mmio::write(gic_word, 0);
            break;
        }
        if mct.micros() - begin > GIC_FLAG_TIMEOUT_US {
            break;
        }
    }
    loop {
        if is_online(core) {
            probe.arrived = Ok(mct.micros() - begin);
            break;
        }
        if mct.micros() - begin > BOOT_TIMEOUT_US {
            break;
        }
        cpu::sev();
        mct.delay_us(BOOT_RETRY_US);
    }
    // `bL_inbound_setup`'s `clear_boot_flag(cpu, SWITCH)`.
    mmio::write(state_word, state_before);
    probe.power = pmu::core_power_status(index);
    probe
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
