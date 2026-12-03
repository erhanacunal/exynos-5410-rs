//! The PowerVR SGX544MP3: power domain, clocks, reset, and its ID registers (phase G0 of
//! `docs/PLAN.md`). Nothing runs on it yet: no microkernel, no MMU.
//!
//! The sequence is the vendor kernel's, written down in `docs/gpu-srvinit.md`:
//!
//! - power domain: `mach-exynos/pm_domains.c` `exynos_pd_power` with the 5410's
//!   `G3D_CONFIGURATION` (`regs-pmu.h:667-669`) and its three `SYS_PWR` registers
//!   (`exynos5_pwr_reg_g3d`); the domain's clocks (`sgx_core`, `sgx_hyd`) are on while it
//!   switches;
//! - clocks: `mach-exynos/clock-exynos5410.c` (`exynos5_vpll_set_rate` and its table,
//!   `exynos5_clk_mout_g3d`, `_sclk_g3d_core`, `_hydra`, `_core_sub`, `_hydra_sub`, the
//!   `sgx_core` and `sgx_hyd` gates), at the driver's default 350 MHz
//!   (`drivers/gpu/pvr/services4/system/exynos5410/sec_control_pwr_clk.c:31`);
//! - reset: `drivers/gpu/pvr/services4/srvkm/devices/sgx/sgxreset.c:670-812`, the
//!   `SGX_FEATURE_MP` version, with the values the vendor headers give for this core's
//!   build (`SGX544`, revision 115, 3 cores, system cache).
//!
//! Register offsets are from the GPU's base, [`soc::SGX_BASE`]. The master ("hydra")
//! registers are at 0x4000..0x8000; core `n`'s at `0x8000 + n * 0x4000`
//! (`SGX_MP_CORE_SELECT`). Reading any of them with the power domain off stops the bus, so
//! every read here checks [`is_powered`] first.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::drivers::mct::Mct;
use crate::{mmio, soc};

/// Cores of the MP3.
pub const CORES: usize = 3;

/// PMU: `EXYNOS5410_G3D_CONFIGURATION`; `+4` is its status, `+8` its option register.
const G3D_CONFIGURATION: usize = soc::PMU_BASE + 0x4080;
const G3D_STATUS: usize = soc::PMU_BASE + 0x4084;
/// PMU: `EXYNOS5_CMU_CLKSTOP_G3D_SYS_PWR_REG`, `_SYSCLK_`, `_RESET_`; written 0 before every
/// switch of the domain.
const G3D_SYS_PWR_REGS: [usize; 3] = [soc::PMU_BASE + 0x148C, soc::PMU_BASE + 0x14CC, soc::PMU_BASE + 0x158C];
/// `EXYNOS_INT_LOCAL_PWR_EN`.
const LOCAL_PWR_EN: u32 = 0x7;

const VPLL_LOCK: usize = soc::CMU_BASE + 0x1_0050;
const VPLL_CON0: usize = soc::CMU_BASE + 0x1_0140;
const VPLL_CON1: usize = soc::CMU_BASE + 0x1_0144;
const VPLL_CON2: usize = soc::CMU_BASE + 0x1_0148;
const CLKSRC_TOP0: usize = soc::CMU_BASE + 0x1_0210;
const CLKSRC_TOP2: usize = soc::CMU_BASE + 0x1_0218;
const CLKSRC_TOP3: usize = soc::CMU_BASE + 0x1_021C;
const CLKDIV_TOP3: usize = soc::CMU_BASE + 0x1_051C;
const CLKGATE_BUS_G3D: usize = soc::CMU_BASE + 0x1_0738;
const CLKGATE_IP_G3D: usize = soc::CMU_BASE + 0x1_0930;

const PLL_ENABLE: u32 = 1 << 31;
const PLL_LOCKED: u32 = 1 << 29;
/// `VPLL_CON2[31]`: set gates FOUT_VPLL off (`exynos5_vpll_ctrl`).
const VPLL_CON2_GATE: u32 = 1 << 31;
/// `CLKSRC_TOP2[16]`: `mout_vpll` takes FOUT_VPLL instead of `vpll_src` (24 MHz).
const TOP2_MOUT_VPLL: u32 = 1 << 16;
/// `CLKSRC_TOP0[24]`: `mout_g3d` takes `mout_vpll` instead of `mout_cpll`.
const TOP0_MOUT_G3D_VPLL: u32 = 1 << 24;
/// `CLKSRC_TOP3[28]`, `[29]`: `sclk_g3d_core_sub`, `_hydra_sub` take the dividers instead of
/// the crystal.
const TOP3_G3D_SUB: u32 = (1 << 28) | (1 << 29);
/// `CLKDIV_TOP3[2:0]` `sclk_g3d_core`, `[5:3]` `sclk_g3d_hydra`.
const DIV_TOP3_G3D: u32 = 0x3F;
/// `CLKGATE_IP_G3D`: `sgx_core` bit 8, `sgx_hyd` bits 1, 4-6, 9-12.
const GATE_SGX_CORE: u32 = 1 << 8;
const GATE_SGX_HYD: u32 = (1 << 12) | (1 << 11) | (1 << 10) | (1 << 9) | (1 << 6) | (1 << 5) | (1 << 4) | (1 << 1);

/// The rate the GPU starts at (the driver's default), and the one the microkernel's timer is
/// set for (`sgx_uk`: at another rate its ticks are that much longer or shorter).
pub const CLOCK_HZ: u32 = 350_000_000;

/// The rates VPLL is set to: `exynos5_vpll_div`'s (MHz, P, M, S; K 0), fastest first.
pub const RATES: [(u32, u32, u32, u32); 6] =
    [(532, 3, 133, 1), (480, 3, 240, 2), (350, 3, 175, 2), (266, 3, 133, 2), (177, 2, 118, 3), (89, 3, 178, 4)];

/// The rate VPLL is set to (and started at again after standby), in MHz.
static RATE_MHZ: AtomicU32 = AtomicU32::new(CLOCK_HZ / 1_000_000);

/// The rate VPLL is set to, in MHz ([`set_rate`]).
pub fn rate_mhz() -> u32 {
    RATE_MHZ.load(Ordering::Relaxed)
}

/// VPLL relocked at `mhz`, one of [`RATES`] (else nothing), as [`start_vpll`] does: the GPU
/// runs on the crystal for the ~100 µs of the lock, so it must be idle. Its voltage is the
/// caller's ([`g3dfreq`](crate::g3dfreq) sets both, in order).
pub fn set_rate(mhz: u32) -> Result<(), Error> {
    if !RATES.iter().any(|r| r.0 == mhz) {
        return Ok(());
    }
    RATE_MHZ.store(mhz, Ordering::Relaxed);
    start_vpll()
}

/// `EUR_CR_CLKGATECTL`: clock gating of the core's units.
pub const CLKGATECTL: usize = 0x0000;
/// `EUR_CR_CLKGATECTL2`: clock gating, the second half.
pub const CLKGATECTL2: usize = 0x0004;
/// `EUR_CR_CLKGATESTATUS`: which units' clocks are running.
pub const CLKGATESTATUS: usize = 0x0008;
/// `EUR_CR_POWER`: pipes to switch off; 0 for all on.
pub const POWER: usize = 0x001C;
/// `EUR_CR_CORE_ID`: ID in bits 31:16, cores in 11:8.
pub const CORE_ID: usize = 0x0020;
/// `EUR_CR_CORE_REVISION`: designer, major, minor, maintenance, a byte each.
pub const CORE_REVISION: usize = 0x0024;
/// `EUR_CR_BIF_CTRL`: the memory interface's control.
pub const BIF_CTRL: usize = 0x0C00;
/// `EUR_CR_BIF_INT_STAT`: memory interface faults.
pub const BIF_INT_STAT: usize = 0x0C04;
/// `EUR_CR_BIF_FAULT`: the faulting device virtual address.
pub const BIF_FAULT: usize = 0x0C08;
/// `EUR_CR_BIF_DIR_LIST_BASE1`; lists 2 to 7 follow at 4-byte steps.
pub const BIF_DIR_LIST_BASE1: usize = 0x0C38;
/// `EUR_CR_BIF_BANK_SET`.
pub const BIF_BANK_SET: usize = 0x0C74;
/// `EUR_CR_BIF_BANK0`: which directory list each requestor uses (EDM in bits 3:0).
pub const BIF_BANK0: usize = 0x0C78;
/// `EUR_CR_BIF_DIR_LIST_BASE0`.
pub const BIF_DIR_LIST_BASE0: usize = 0x0C84;
/// `EUR_CR_BIF_CTRL_INVAL`: invalidates the BIF's directory and table caches.
pub const BIF_CTRL_INVAL: usize = 0x0C34;
/// `EUR_CR_BIF_MEM_REQ_STAT`: outstanding reads in bits 7:0.
pub const BIF_MEM_REQ_STAT: usize = 0x0CA8;
/// `EUR_CR_EVENT_STATUS2`.
pub const EVENT_STATUS2: usize = 0x0118;
/// `EUR_CR_EVENT_STATUS`.
pub const EVENT_STATUS: usize = 0x012C;
/// `EUR_CR_EVENT_HOST_ENABLE`: which events raise the GPU's interrupt.
pub const EVENT_HOST_ENABLE: usize = 0x0130;
/// `EUR_CR_EVENT_HOST_CLEAR`: clears events.
pub const EVENT_HOST_CLEAR: usize = 0x0134;
/// `EUR_CR_EVENT_HOST_CLEAR2`.
pub const EVENT_HOST_CLEAR2: usize = 0x0114;
/// `EVENT_STATUS.SW_EVENT`: the microkernel signalling the host.
pub const EVENT_SW: u32 = 1 << 14;
/// `EVENT_STATUS.MASTER_INTERRUPT`, cleared with any event.
pub const EVENT_MASTER_INTERRUPT: u32 = 1 << 31;
/// `EUR_CR_EVENT_KICK2`: bit 0 starts the EDM's event PDS program (the kernel's microkernel
/// start, on core 0).
pub const EVENT_KICK2: usize = 0x0AC0;
/// `EUR_CR_EVENT_KICK`: bit 0 tells the microkernel (on core 0) that the kernel CCB has a new
/// command.
pub const EVENT_KICK: usize = 0x0AC8;
/// The event PDS program enable; init script part 2 writes 0x2200C000 in core 0's bank.
/// Not in the GPL headers: the name is ours.
pub const EVENT_PDS_ENABLE: usize = 0x0A58;
/// The event PDS program's code address (bits 31:4); part 2 writes the `INIT_PRIM1` program's
/// address in core 0's bank. The name is ours.
pub const EVENT_PDS_EXEC: usize = 0x0A68;
/// The event PDS program's data; part 2 writes 1 for `INIT_PRIM1`. The name is ours.
pub const EVENT_PDS_DATA: usize = 0x0A6C;
/// The event PDS program's info; part 2 writes 0x12001. The name is ours.
pub const EVENT_PDS_INFO: usize = 0x0A70;
/// The master's BIF fault status, assumed laid out as [`BIF_INT_STAT`] (the debug script
/// prints 0x4C08 next to it).
pub const MASTER_BIF_INT_STAT: usize = 0x4C04;
/// The master's BIF fault address, as [`BIF_FAULT`].
pub const MASTER_BIF_FAULT: usize = 0x4C08;
/// `EUR_CR_MASTER_CORE`: cores enabled − 1 in bits 1:0.
pub const MASTER_CORE: usize = 0x4000;
/// `EUR_CR_MASTER_CORE_ID`: as [`CORE_ID`], for the master.
pub const MASTER_CORE_ID: usize = 0x4010;
/// `EUR_CR_MASTER_CORE_REVISION`: as [`CORE_REVISION`], for the master.
pub const MASTER_CORE_REVISION: usize = 0x4014;
/// The master's clock gating of the cores: 2 bits per core (2 = automatic), written 0x2A by
/// `libsrv_init.so`'s init script part 1. Not in the GPL headers; named from
/// `SGX_CLIENT_INIT_INFO`, where 0x4008 is `ui32MasterClkGateStatusReg` with the mask
/// `(1 << cores) - 1`.
pub const MASTER_CLKGATECTL: usize = 0x4004;
/// The master's clock status of the cores (`ui32MasterClkGateStatusReg`).
pub const MASTER_CLKGATESTATUS: usize = 0x4008;
/// The master's clock gating of its own units: 2 bits each, written 0x2AA by part 1.
pub const MASTER_CLKGATECTL2: usize = 0x4020;
/// Their status, mask 0x1F (`ui32MasterClkGateStatus2Reg`).
pub const MASTER_CLKGATESTATUS2: usize = 0x4024;
/// `EUR_CR_MASTER_SOFT_RESET`: soft reset of the hydra's units and the cores.
pub const MASTER_SOFT_RESET: usize = 0x4080;
/// `EUR_CR_MASTER_BIF_CTRL`: the master's memory interface.
pub const MASTER_BIF_CTRL: usize = 0x4C00;
/// `EUR_CR_MASTER_SLC_CTRL`: the system level cache.
pub const MASTER_SLC_CTRL: usize = 0x4D00;
/// `EUR_CR_MASTER_SLC_CTRL_BYPASS`: requests that bypass the system level cache.
pub const MASTER_SLC_CTRL_BYPASS: usize = 0x4D04;

/// `MASTER_SOFT_RESET`: cores 0-3, IPF, DPM, VDM, SLC, BIF, PTLA (not MCI, which is for
/// hardware recovery).
const SOFT_RESET_ALL: u32 = 0x5FF;
/// `MASTER_SLC_CTRL`: `USSE_INVAL_REQ0`, ARB page size 0xC.
const SLC_CTRL: u32 = 0x0004_C000;
/// `MASTER_SLC_CTRL_BYPASS`: `BYP_CC`.
const SLC_CTRL_BYPASS: u32 = 0x0400_0000;
/// The clock gating `SGXInitClocks` writes: `ui32ClkGateCtl`, `ui32ClkGateCtl2` as
/// `libsrv_init.so`'s `SGXInit` sets them.
const CLKGATECTL_VALUE: u32 = 0x002A_AAAA;
const CLKGATECTL2_VALUE: u32 = 0x0A8A_8AAA;
/// `SGX_FEATURE_BIF_NUM_DIRLISTS`: 8.
const DIR_LISTS: usize = 8;
/// `SGX_BIF_DIR_LIST_INDEX_EDM`: the directory list the EDM (the microkernel) uses.
pub const DIR_LIST_EDM: usize = 7;
/// `EUR_CR_BIF_CTRL_INVAL_ALL`.
const BIF_INVAL_ALL: u32 = 1 << 3;
/// `EUR_CR_BIF_CTRL_CLEAR_FAULT`.
const BIF_CLEAR_FAULT: u32 = 1 << 4;

/// The offset of per-core register `reg` of core `core` (`SGX_MP_CORE_SELECT`).
pub const fn core_reg(reg: usize, core: usize) -> usize {
    reg + (core + 2) * 0x4000
}

/// Whether the G3D power domain is on (`G3D_STATUS[2:0]` all set).
pub fn is_powered() -> bool {
    mmio::read(G3D_STATUS) & LOCAL_PWR_EN == LOCAL_PWR_EN
}

/// The PMU's `G3D_CONFIGURATION` and `G3D_STATUS` as read.
pub fn power_registers() -> (u32, u32) {
    (mmio::read(G3D_CONFIGURATION), mmio::read(G3D_STATUS))
}

/// The CMU registers of the GPU's clocks, with their names.
pub fn clock_registers() -> [(&'static str, u32); 10] {
    [
        ("VPLL_LOCK", mmio::read(VPLL_LOCK)),
        ("VPLL_CON0", mmio::read(VPLL_CON0)),
        ("VPLL_CON1", mmio::read(VPLL_CON1)),
        ("VPLL_CON2", mmio::read(VPLL_CON2)),
        ("SRC_TOP0", mmio::read(CLKSRC_TOP0)),
        ("SRC_TOP2", mmio::read(CLKSRC_TOP2)),
        ("SRC_TOP3", mmio::read(CLKSRC_TOP3)),
        ("DIV_TOP3", mmio::read(CLKDIV_TOP3)),
        ("GATE_BUS", mmio::read(CLKGATE_BUS_G3D)),
        ("GATE_IP", mmio::read(CLKGATE_IP_G3D)),
    ]
}

/// The rate of `sclk_g3d_core` from the CMU as it is: 0 if a mux on the way does not take
/// VPLL or VPLL is not running, as this code only ever sets that path up.
pub fn core_clock_hz() -> u32 {
    let con0 = mmio::read(VPLL_CON0);
    let vpll_on = con0 & PLL_ENABLE != 0
        && con0 & PLL_LOCKED != 0
        && mmio::read(VPLL_CON2) & VPLL_CON2_GATE == 0
        && mmio::read(CLKSRC_TOP2) & TOP2_MOUT_VPLL != 0
        && mmio::read(CLKSRC_TOP0) & TOP0_MOUT_G3D_VPLL != 0;
    if !vpll_on {
        return 0;
    }
    let vpll = crate::clock::pll2650_hz(con0, mmio::read(VPLL_CON1));
    vpll / ((mmio::read(CLKDIV_TOP3) & 0x7) + 1)
}

/// What can go wrong bringing the GPU up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The power domain did not report on within 1 ms; the status register as last read.
    PowerTimeout(u32),
    /// VPLL did not lock within 10 ms; `VPLL_CON0` as last read.
    VpllTimeout(u32),
}

/// Switches the G3D power domain on, as `exynos_pd_power(…, true)` does: the domain's clock
/// gates open, the `SYS_PWR` registers cleared, `LOCAL_PWR_EN` written, the status polled
/// for 1 ms. Leaves the gates open.
pub fn power_on() -> Result<(), Error> {
    mmio::modify(CLKGATE_IP_G3D, 0, GATE_SGX_CORE | GATE_SGX_HYD);
    for reg in G3D_SYS_PWR_REGS {
        mmio::write(reg, 0);
    }
    mmio::write(G3D_CONFIGURATION, LOCAL_PWR_EN);
    let mct = Mct::new();
    let begin = mct.micros();
    loop {
        let status = mmio::read(G3D_STATUS);
        if status & LOCAL_PWR_EN == LOCAL_PWR_EN {
            return Ok(());
        }
        if mct.micros() - begin > 1000 {
            return Err(Error::PowerTimeout(status));
        }
    }
}

/// Starts VPLL at [`rate_mhz`] as `exynos5_vpll_set_rate` and `exynos5_vpll_ctrl` do: `mout_vpll`
/// to the crystal, P, M, S and the enable bit in `CON0`, K 0, lock time 3000 × P, wait for the
/// lock, open the `CON2` gate, `mout_vpll` back to FOUT_VPLL. Nothing else this crate drives
/// runs from VPLL (FIMD takes MPLL/BPLL).
pub fn start_vpll() -> Result<(), Error> {
    let mhz = rate_mhz();
    let &(_, p, m, s) = RATES.iter().find(|r| r.0 == mhz).unwrap_or(&RATES[2]);
    mmio::modify(CLKSRC_TOP2, TOP2_MOUT_VPLL, 0);
    let con0 = mmio::read(VPLL_CON0) & !((0x3FF << 16) | (0x3F << 8) | 0x7);
    mmio::write(VPLL_LOCK, 3000 * p);
    mmio::write(VPLL_CON0, con0 | PLL_ENABLE | (m << 16) | (p << 8) | s);
    mmio::modify(VPLL_CON1, 0xFFFF, 0);
    let mct = Mct::new();
    let begin = mct.micros();
    loop {
        let con0 = mmio::read(VPLL_CON0);
        if con0 & PLL_LOCKED != 0 {
            break;
        }
        if mct.micros() - begin > 10_000 {
            return Err(Error::VpllTimeout(con0));
        }
    }
    mmio::modify(VPLL_CON2, VPLL_CON2_GATE, 0);
    mmio::modify(CLKSRC_TOP2, 0, TOP2_MOUT_VPLL);
    Ok(())
}

/// Routes VPLL to the GPU undivided (`sec_gpu_clock_enable`: `gpu_clock_set_parent`, then the
/// rate): `mout_g3d` from `mout_vpll`, both dividers 1, the `_sub` muxes from them, the gates
/// open; then the 1 µs the driver waits "for more than 10 clocks to proper reset SGX core".
pub fn clocks_on() {
    mmio::modify(CLKSRC_TOP0, 0, TOP0_MOUT_G3D_VPLL);
    mmio::modify(CLKDIV_TOP3, DIV_TOP3_G3D, 0);
    mmio::modify(CLKSRC_TOP3, 0, TOP3_G3D_SUB);
    mmio::modify(CLKGATE_IP_G3D, 0, GATE_SGX_CORE | GATE_SGX_HYD);
    Mct::new().delay_us(1);
}

/// Stops the GPU's clocks for a while (standby), its power domain left on and its state with
/// it: the core's clock gates closed, `mout_vpll` back to the crystal, VPLL gated and off.
/// The GPU must be idle. [`start_vpll`], then [`clocks_on`], start them again.
pub fn clocks_off() {
    mmio::modify(CLKGATE_IP_G3D, GATE_SGX_CORE | GATE_SGX_HYD, 0);
    mmio::modify(CLKSRC_TOP2, TOP2_MOUT_VPLL, 0);
    mmio::modify(VPLL_CON2, 0, VPLL_CON2_GATE);
    mmio::modify(VPLL_CON0, PLL_ENABLE, 0);
}

/// The first readable offset. Below the master's registers, 0..0x4000 is a window that
/// broadcasts writes to every core (measured: `CLKGATECTL` written at 0x0 reads back in all
/// three cores' banks), and a read there stops the bus (measured: `CORE_ID` at 0x20 hung the
/// CPU). The kernel only ever writes there and reads per-core registers through
/// [`core_reg`], as its debug script does.
pub const FIRST_READABLE: usize = 0x4000;

/// Reads GPU register `offset`, or `None` with the power domain off.
///
/// # Panics
///
/// If `offset` is below [`FIRST_READABLE`].
pub fn read(offset: usize) -> Option<u32> {
    assert!(offset >= FIRST_READABLE, "GPU offset {offset:#x} is write-only here");
    if !is_powered() {
        return None;
    }
    Some(mmio::read(soc::SGX_BASE + offset))
}

/// Reads GPU register `offset` whatever it is, as the kernel's interrupt handler reads
/// `EVENT_STATUS` at 0x12c.
///
/// # Safety
///
/// Below [`FIRST_READABLE`] a read can stop the bus for good (measured before init script
/// part 1); with the power domain off any read does.
pub unsafe fn read_unchecked(offset: usize) -> u32 {
    mmio::read(soc::SGX_BASE + offset)
}

/// Writes GPU register `offset`.
///
/// # Panics
///
/// With the power domain off.
pub fn write(offset: usize, value: u32) {
    assert!(is_powered(), "the G3D power domain is off");
    mmio::write(soc::SGX_BASE + offset, value);
}

/// `SGXResetSleep`: `SGXWaitClocks(100)`, 100 GPU clocks rounded up to the next microsecond.
fn reset_sleep() {
    Mct::new().delay_us(1 + u64::from(100 * 1_000_000 / CLOCK_HZ));
}

/// `libsrv_init.so`'s init script part 1, which the kernel runs before the reset
/// (`SGXInitialise`): all three cores enabled, the master's clock gating of its units and of
/// the cores set to automatic. Each write is read back, as the script does.
///
/// It must come first: as the bootloader leaves the GPU, `MASTER_CLKGATECTL` is 0, the
/// cores' clocks are off, and any access to a core's registers stops the bus (measured: a read
/// of core 0's `CLKGATECTL` at 0x8000 hung the CPU without it, and answered with it).
///
/// # Panics
///
/// With the power domain off.
pub fn init_part1() {
    write(MASTER_CORE, CORES as u32 - 1);
    let _ = read(MASTER_CORE);
    write(MASTER_CLKGATECTL2, 0x2AA);
    let _ = read(MASTER_CLKGATECTL2);
    write(MASTER_CLKGATECTL, 0x2A);
}

/// Writes per-core register `offset` of every core, what a write to the broadcast window does
/// (the kernel writes `offset` itself there), through the banks where it was tried.
fn write_cores(offset: usize, value: u32) {
    for core in 0..CORES {
        write(core_reg(offset, core), value);
    }
}

/// The MP reset (`SGXReset`, `SGX_FEATURE_MP`): hydra and cores into soft reset, the master
/// BIF and system cache set up, the resets removed, the cores' clock gating as
/// `libsrv_init.so` sets it (`SGXInitClocks`), and the BIF contexts cleared
/// (`SGXResetInitBIFContexts`). The EDM's page directory (`SGXResetSetupBIFContexts`) is left
/// unset: there is no GPU MMU yet. The default pipe count is written after it, as
/// `SGXInitialise` does. [`init_part1`] must have run.
///
/// # Panics
///
/// With the power domain off.
pub fn reset() {
    write(MASTER_SOFT_RESET, SOFT_RESET_ALL);
    reset_sleep();
    write(MASTER_BIF_CTRL, 0);
    write(MASTER_SLC_CTRL, SLC_CTRL);
    write(MASTER_SLC_CTRL_BYPASS, SLC_CTRL_BYPASS);
    reset_sleep();
    write(MASTER_SOFT_RESET, 0);
    reset_sleep();
    write_cores(CLKGATECTL, CLKGATECTL_VALUE);
    write_cores(CLKGATECTL2, CLKGATECTL2_VALUE);
    reset_sleep();
    write_cores(BIF_CTRL, 0);
    write_cores(BIF_BANK_SET, 0);
    write_cores(BIF_BANK0, 0);
    write_cores(BIF_DIR_LIST_BASE0, 0);
    for list in 1..DIR_LISTS {
        write_cores(BIF_DIR_LIST_BASE1 + 4 * (list - 1), 0);
    }
    write_cores(POWER, 0);
}

/// Points every BIF directory list of every core at the page directory at `directory`
/// (physical), the EDM's bank at list [`DIR_LIST_EDM`] as `SGXResetSetupBIFContexts` does,
/// the MMU on for all requestors (`BIF_CTRL` 0: the bootloader leaves 0xEF600, most of them
/// bypassing it), and the directory caches invalidated (`SGXResetInvalDC`). Pointing all lists
/// at one directory means that whichever a requestor uses, it walks this one.
///
/// # Panics
///
/// With the power domain off, or `directory` not on a page boundary.
pub fn set_directory(directory: u32) {
    assert!(directory & 0xFFF == 0, "page directory {directory:#x} not on a page");
    write_cores(BIF_DIR_LIST_BASE0, directory);
    for list in 1..DIR_LISTS {
        write_cores(BIF_DIR_LIST_BASE1 + 4 * (list - 1), directory);
    }
    write_cores(BIF_BANK0, DIR_LIST_EDM as u32);
    write_cores(BIF_CTRL, 0);
    write_cores(BIF_CTRL_INVAL, BIF_INVAL_ALL);
}

/// Clears the BIF's fault state on every core (`BIF_CTRL.CLEAR_FAULT` up and down).
pub fn clear_bif_fault() {
    write_cores(BIF_CTRL, BIF_CLEAR_FAULT);
    write_cores(BIF_CTRL, 0);
}

/// Init script part 2 without what needs the microkernel (its PDS programs' addresses, the
/// event kicker): the PDS, USE and DMS set-up the stock driver writes after loading it, and
/// the `USE_CODE_BASE` registers at the shader heaps. Interrupts stay off
/// (`EVENT_HOST_ENABLE` 0).
///
/// # Panics
///
/// With the power domain off.
pub fn init_part2_fixed() {
    use super::sgx_mmu::{HEAPS, KERNEL_CODE_HEAP};
    for (offset, value) in [
        (0x0130, 0),
        (0x0110, 0),
        (0x013C, 0),
        (0x0A7C, 0),
        (0x0A80, 0),
        (0x0A74, 0x0020_8200),
        (0x0ABC, 0x40),
        (0x0AB8, 1),
        (0x0800, 0x10),
        (0x0818, 0),
        (0x0804, 0xC00),
        (0x0814, 0xFFFF),
        (0x0A00, 0x0007_C000),
    ] {
        write(offset, value);
    }
    let pixel = HEAPS.iter().find(|h| h.name == "PixelShaderUSSE").map_or(0, |h| h.base);
    let vertex = HEAPS.iter().find(|h| h.name == "VertexShaderUSSE").map_or(0, |h| h.base);
    for i in 0..10 {
        write(0x0A0C + 4 * i, ((pixel + (i as u32) * (8 << 20)) >> 6) | 0x0400_0000);
    }
    for i in 0..4 {
        write(0x0A34 + 4 * i, (vertex + (i as u32) * (8 << 20)) >> 6);
    }
    write(0x0A48, (KERNEL_CODE_HEAP >> 6) | 0x0C00_0000);
    write(0x0B30, 0x100);
    write(0x0BB4, 0);
}

/// Starts an event PDS program on core 0 the way the kernel starts the microkernel: the
/// program's address, data and info in core 0's event PDS registers, the event enable
/// `libsrv_init.so` writes there, then `EVENT_KICK2`.
///
/// # Panics
///
/// With the power domain off.
pub fn kick_edm(exec: u32, data: u32, info: u32) {
    write(core_reg(EVENT_PDS_EXEC, 0), exec & !0xF);
    write(core_reg(EVENT_PDS_DATA, 0), data);
    write(core_reg(EVENT_PDS_INFO, 0), info);
    write(core_reg(EVENT_PDS_ENABLE, 0), 0x2200_C000);
    write(core_reg(EVENT_KICK2, 0), 1);
}

/// The interrupt handler's work (`SGX_ISRHandler`): `EVENT_STATUS` as far as
/// `EVENT_HOST_ENABLE` lets it interrupt, and if the microkernel's SW event is among it, that
/// and the master interrupt cleared. Returns the events seen, `None` if none was enabled.
/// What the microkernel wanted is in its host control (`ui32InterruptFlags`).
///
/// The two registers are read at 0x12c and 0x130, below [`FIRST_READABLE`], as the kernel
/// does: there the events of all cores show (measured: 0x80004000, master interrupt and SW
/// event, while core 0's own copy at 0x812c held only the timer bit, and its
/// `EVENT_HOST_ENABLE` 0).
///
/// # Safety
///
/// Init script part 1 must have run and the power domain be on: before part 1 a read below
/// 0x4000 stops the bus.
pub unsafe fn acknowledge_interrupt() -> Option<u32> {
    // SAFETY: the caller's guarantee.
    let status = unsafe { read_unchecked(EVENT_STATUS) & read_unchecked(EVENT_HOST_ENABLE) };
    if status & EVENT_SW == 0 {
        return None;
    }
    write(EVENT_HOST_CLEAR, EVENT_SW | EVENT_MASTER_INTERRUPT);
    write(EVENT_HOST_CLEAR2, 0);
    Some(status)
}

/// A BIF's fault registers, decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BifFault {
    /// `BIF_INT_STAT` as read.
    pub int_stat: u32,
    /// `BIF_FAULT` as read.
    pub fault: u32,
}

impl BifFault {
    /// Core `core`'s, or the master's with `None`; `None` with the power off.
    pub fn read(core: Option<usize>) -> Option<Self> {
        let (stat, fault) = match core {
            Some(core) => (core_reg(BIF_INT_STAT, core), core_reg(BIF_FAULT, core)),
            None => (MASTER_BIF_INT_STAT, MASTER_BIF_FAULT),
        };
        Some(BifFault { int_stat: read(stat)?, fault: read(fault)? })
    }

    /// `FAULT_REQ`, bits 13:0: which requestors faulted.
    pub fn requestors(&self) -> u32 {
        self.int_stat & 0x3FFF
    }

    /// `FAULT_TYPE`, bits 18:16.
    pub fn fault_type(&self) -> u32 {
        (self.int_stat >> 16) & 0x7
    }

    /// The faulting page's device virtual address (`BIF_FAULT` bits 31:12).
    pub fn address(&self) -> u32 {
        self.fault & 0xFFFF_F000
    }

    /// Whether a fault is reported.
    pub fn faulted(&self) -> bool {
        self.requestors() != 0
    }
}

/// `EUR_CR_CORE_ID` decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CoreId {
    /// The register as read.
    pub raw: u32,
    /// Bits 31:16.
    pub id: u16,
    /// `CONFIG_CORES`, bits 11:8.
    pub cores: u8,
    /// `CONFIG_SLC`, bits 15:12.
    pub slc: u8,
    /// `CONFIG_MULTI`, bit 0.
    pub multi: bool,
}

impl CoreId {
    /// Decodes `raw` (`sgx544defs.h:236-253`; the master's register has the same fields).
    pub const fn decode(raw: u32) -> Self {
        Self { raw, id: (raw >> 16) as u16, cores: ((raw >> 8) & 0xF) as u8, slc: ((raw >> 12) & 0xF) as u8, multi: raw & 1 != 0 }
    }
}

/// `EUR_CR_CORE_REVISION` decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Revision {
    /// The register as read.
    pub raw: u32,
    /// Bits 31:24.
    pub designer: u8,
    /// Bits 23:16.
    pub major: u8,
    /// Bits 15:8.
    pub minor: u8,
    /// Bits 7:0.
    pub maintenance: u8,
}

impl Revision {
    /// Decodes `raw` (`sgx544defs.h:256-267`).
    pub const fn decode(raw: u32) -> Self {
        Self { raw, designer: (raw >> 24) as u8, major: (raw >> 16) as u8, minor: (raw >> 8) as u8, maintenance: raw as u8 }
    }
}
