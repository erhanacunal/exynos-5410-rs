//! The Cortex-A15 cluster's clock (`armclk`, from APLL), changed as the vendor kernel changes
//! it, and only downwards from the rate SBOOT left.
//!
//! From `drivers/cpufreq/exynos5410-cpufreq.c`: the APLL settings
//! (`exynos5410_apll_pms_table_CA15`) and the `CLK_DIV_CPU0`/`CLK_DIV_CPU1` dividers
//! (`clkdiv_cpu0_5410_CA15`, `clkdiv_cpu1_5410_CA15`) of each level, and
//! `exynos5410_set_frequency_CA15`'s order: going down, the dividers first, then the PLL;
//! going up, the PLL first. When only APLL's S changes, S is written in place; otherwise the
//! cores run from MPLL while APLL relocks (`exynos5410_set_apll_CA15`).
//!
//! The voltage (`vdd_arm`, S2MPS11 BUCK2) is never changed here: SBOOT set it for its own rate,
//! and every rate below that runs at least as safely on it. So [`init`] records SBOOT's rate as
//! the ceiling and [`set_mhz`] refuses anything above it. Lowering the voltage with the rate
//! (the kernel's ASV table) would save more power; that is not done.

use core::sync::atomic::{AtomicU32, Ordering};

use crate::drivers::mct::Mct;
use crate::{clock, cpu, mmio, soc};

const APLL_LOCK: usize = soc::CMU_BASE;
const APLL_CON0: usize = soc::CMU_BASE + 0x100;
const CLKSRC_CPU: usize = soc::CMU_BASE + 0x200;
const CLKMUX_STATCPU: usize = soc::CMU_BASE + 0x400;
const CLKDIV_CPU0: usize = soc::CMU_BASE + 0x500;
const CLKDIV_CPU1: usize = soc::CMU_BASE + 0x504;
const CLKDIV_STATCPU0: usize = soc::CMU_BASE + 0x600;
const CLKDIV_STATCPU1: usize = soc::CMU_BASE + 0x604;

const PLL_LOCKED: u32 = 1 << 29;
const PMS_MASK: u32 = (0x3FF << 16) | (0x3F << 8) | 0x7;
/// `mout_apll`: FOUT of APLL rather than the crystal.
const SRC_APLL_FOUT: u32 = 1 << 0;
/// `mout_cpu`: MPLL rather than `mout_apll`.
const SRC_CPU_MPLL: u32 = 1 << 16;
const STAT_CORE_SHIFT: u32 = 16;
/// The fields of `CLK_DIV_CPU0` the kernel sets: ARM, CPUD, ACP, ATB, PCLK_DBG, APLL, ARM2.
const DIV0_SHIFTS: [u32; 7] = [0, 4, 8, 16, 20, 24, 28];
/// Of `CLK_DIV_CPU1`: COPY, HPM.
const DIV1_SHIFTS: [u32; 2] = [0, 4];
/// How long a mux, divider or lock may take before giving up. The lock time is 250 × P cycles
/// of the 24 MHz input, at most 63 µs.
const TIMEOUT_US: u64 = 1000;

/// One rate of the A15 cluster.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Level {
    /// The rate, in MHz.
    pub mhz: u32,
    /// APLL's M, P and S, as in `APLL_CON0`.
    pub pms: u32,
    /// The `CLK_DIV_CPU0` fields, in the order of `DIV0_SHIFTS`.
    pub div0: [u8; 7],
}

const fn level(mhz: u32, m: u32, p: u32, s: u32, atb: u8) -> Level {
    Level { mhz, pms: (m << 16) | (p << 8) | s, div0: [0, 2, 0, atb, atb, 3, 0] }
}

/// The kernel's levels L4 (1600 MHz) to L18 (200 MHz), fastest first. ATB and PCLK_DBG
/// divide by 8 down to 1100 MHz, 7 to 900, 6 to 700, 5 at 600, 4 below.
pub const LEVELS: [Level; 15] = [
    level(1600, 200, 3, 0, 7),
    level(1500, 250, 4, 0, 7),
    level(1400, 175, 3, 0, 7),
    level(1300, 325, 6, 0, 7),
    level(1200, 200, 4, 0, 7),
    level(1100, 275, 3, 1, 7),
    level(1000, 250, 3, 1, 6),
    level(900, 150, 2, 1, 6),
    level(800, 200, 3, 1, 5),
    level(700, 175, 3, 1, 5),
    level(600, 200, 4, 1, 4),
    level(500, 250, 3, 2, 3),
    level(400, 200, 3, 2, 3),
    level(300, 400, 4, 3, 3),
    level(200, 200, 3, 3, 3),
];
/// `clkdiv_cpu1_5410_CA15`: the same at every level.
const DIV1: [u8; 2] = [7, 7];

/// Why a rate was not set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// [`init`] was not called, or this core is not a Cortex-A15.
    NotInitialised,
    /// Not one of [`LEVELS`].
    UnknownRate(u32),
    /// Above the ceiling [`init`] recorded, which needs more voltage than SBOOT set.
    AboveCeiling {
        /// The rate asked for, in MHz.
        mhz: u32,
        /// The ceiling, in MHz.
        ceiling: u32,
    },
    /// A mux, divider or the PLL lock did not settle. The cores may be left on MPLL.
    Timeout(&'static str),
}

/// The highest rate allowed, in MHz; 0 before [`init`].
static CEILING_MHZ: AtomicU32 = AtomicU32::new(0);

/// The registers that decide the rate, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registers {
    /// `APLL_CON0`.
    pub apll_con0: u32,
    /// `CLK_SRC_CPU`.
    pub clksrc: u32,
    /// `CLK_DIV_CPU0`.
    pub div0: u32,
    /// `CLK_DIV_CPU1`.
    pub div1: u32,
}

/// Reads [`Registers`].
pub fn registers() -> Registers {
    Registers {
        apll_con0: mmio::read(APLL_CON0),
        clksrc: mmio::read(CLKSRC_CPU),
        div0: mmio::read(CLKDIV_CPU0),
        div1: mmio::read(CLKDIV_CPU1),
    }
}

/// APLL's output, or the crystal if `mout_apll` selects it.
pub fn apll_hz() -> u32 {
    if mmio::read(CLKSRC_CPU) & SRC_APLL_FOUT != 0 { clock::pll35xx_hz(mmio::read(APLL_CON0)) } else { soc::FIN_HZ }
}

/// `armclk` as the registers give it: `mout_cpu` (APLL or MPLL) divided by ARM and ARM2.
pub fn arm_hz() -> u32 {
    let source =
        if mmio::read(CLKSRC_CPU) & SRC_CPU_MPLL != 0 { clock::pll35xx_hz(clock::mpll_con0()) } else { apll_hz() };
    let div0 = mmio::read(CLKDIV_CPU0);
    source / ((div0 & 7) + 1) / (((div0 >> 28) & 7) + 1)
}

/// Records the current rate, rounded to the nearest level at or below it, as the ceiling.
/// Returns it in MHz, or `None` on a Cortex-A7 (KPLL; not handled) or below every level.
pub fn init() -> Option<u32> {
    if !matches!(cpu::core_type(), cpu::CoreType::CortexA15) {
        return None;
    }
    Mct::new().start();
    let mhz = (arm_hz() + 500_000) / 1_000_000;
    let ceiling = LEVELS.iter().find(|level| level.mhz <= mhz)?.mhz;
    CEILING_MHZ.store(ceiling, Ordering::Relaxed);
    Some(ceiling)
}

/// The ceiling [`init`] recorded, in MHz; 0 before it.
pub fn ceiling_mhz() -> u32 {
    CEILING_MHZ.load(Ordering::Relaxed)
}

/// The levels from the ceiling down.
pub fn allowed() -> impl Iterator<Item = &'static Level> {
    let ceiling = ceiling_mhz();
    LEVELS.iter().filter(move |level| level.mhz <= ceiling)
}

/// The fastest allowed level at or below `mhz`, or the slowest level if `mhz` is below all.
pub fn floor_level(mhz: u32) -> &'static Level {
    allowed().find(|level| level.mhz <= mhz).unwrap_or(&LEVELS[LEVELS.len() - 1])
}

/// Sets the A15 cluster to `mhz`, one of [`LEVELS`] at or below the ceiling. All four A15
/// cores share the clock. Call it from one core at a time.
pub fn set_mhz(mhz: u32) -> Result<(), Error> {
    let ceiling = ceiling_mhz();
    if ceiling == 0 {
        return Err(Error::NotInitialised);
    }
    let new = LEVELS.iter().find(|level| level.mhz == mhz).ok_or(Error::UnknownRate(mhz))?;
    if mhz > ceiling {
        return Err(Error::AboveCeiling { mhz, ceiling });
    }
    let old_pms = mmio::read(APLL_CON0) & PMS_MASK;
    let old_hz = arm_hz();
    let same_mp = old_pms >> 8 == new.pms >> 8 && mmio::read(CLKSRC_CPU) & SRC_CPU_MPLL == 0;
    if new.mhz * 1_000_000 <= old_hz {
        set_dividers(new)?;
        if same_mp { set_s(new) } else { relock(new)? }
    } else {
        if same_mp {
            set_s(new)
        } else {
            relock(new)?
        }
        set_dividers(new)?;
    }
    Ok(())
}

fn set_s(new: &Level) {
    mmio::modify(APLL_CON0, 0x7, new.pms & 0x7);
}

fn set_dividers(new: &Level) -> Result<(), Error> {
    let fields = |shifts: &[u32], values: &[u8]| {
        shifts.iter().zip(values).fold((0u32, 0u32), |(mask, value), (&shift, &field)| {
            (mask | (7 << shift), value | (u32::from(field) << shift))
        })
    };
    let (mask0, value0) = fields(&DIV0_SHIFTS, &new.div0);
    mmio::modify(CLKDIV_CPU0, mask0, value0);
    wait("CLK_DIV_STATCPU0", || mmio::read(CLKDIV_STATCPU0) & mask0 & 0x1111_1111 == 0)?;
    let (mask1, value1) = fields(&DIV1_SHIFTS, &DIV1);
    mmio::modify(CLKDIV_CPU1, mask1, value1);
    wait("CLK_DIV_STATCPU1", || mmio::read(CLKDIV_STATCPU1) & mask1 & 0x1111_1111 == 0)
}

/// `exynos5410_set_apll_CA15`: the cores on MPLL, APLL's new M, P and S, its lock, back to
/// APLL.
fn relock(new: &Level) -> Result<(), Error> {
    let core_is = |value: u32| (mmio::read(CLKMUX_STATCPU) >> STAT_CORE_SHIFT) & 7 == value;
    mmio::modify(CLKSRC_CPU, 0, SRC_CPU_MPLL);
    wait("mout_cpu to MPLL", || core_is(2))?;
    let p = (new.pms >> 8) & 0x3F;
    mmio::write(APLL_LOCK, p * 250);
    mmio::modify(APLL_CON0, PMS_MASK, new.pms);
    wait("APLL lock", || mmio::read(APLL_CON0) & PLL_LOCKED != 0)?;
    mmio::modify(CLKSRC_CPU, SRC_CPU_MPLL, 0);
    wait("mout_cpu to APLL", || core_is(1))
}

fn wait(what: &'static str, done: impl Fn() -> bool) -> Result<(), Error> {
    let mct = Mct::new();
    let begin = mct.micros();
    while !done() {
        if mct.micros() - begin > TIMEOUT_US {
            return Err(Error::Timeout(what));
        }
    }
    Ok(())
}
