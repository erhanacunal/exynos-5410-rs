//! The Cortex-A15 cluster's clock (`armclk`, from APLL) and, if asked, its voltage (`vdd_arm`,
//! S2MPS11 BUCK2), changed as the vendor kernel changes them, never above the rate and voltage
//! SBOOT left.
//!
//! From `drivers/cpufreq/exynos5410-cpufreq.c`: the APLL settings
//! (`exynos5410_apll_pms_table_CA15`) and the `CLK_DIV_CPU0`/`CLK_DIV_CPU1` dividers
//! (`clkdiv_cpu0_5410_CA15`, `clkdiv_cpu1_5410_CA15`) of each level, and
//! `exynos5410_set_frequency_CA15`'s order: going down, the dividers first, then the PLL;
//! going up, the PLL first. When only APLL's S changes, S is written in place; otherwise the
//! cores run from MPLL while APLL relocks (`exynos5410_set_apll_CA15`).
//!
//! [`init`] records SBOOT's rate as the ceiling and [`set_mhz`] refuses anything above it: a
//! faster rate may need more voltage than SBOOT set. [`raise_ceiling`], with voltage scaling
//! on, allows a faster level whose voltage for this chip (the ASV table's) is no more than
//! SBOOT's. Until [`enable_voltage_scaling`], the voltage
//! stays as SBOOT left it, which every slower rate runs on at least as safely.
//!
//! With voltage scaling, each rate gets this chip's voltage from the kernel's ASV table
//! ([`Asv`]), never more than SBOOT's, in `exynos_cpufreq_scale`'s order
//! (`drivers/cpufreq/exynos-iks-cpufreq.c`): the voltage raised before a faster rate, lowered
//! after a slower one. When APLL relocks between two rates both below MPLL's (the cores run
//! from MPLL meanwhile), at least the voltage of 800 MHz (`pll_safe_idx`) holds during the
//! change. Below 20 °C the kernel adds 75 mV (`volt_offset`, up to 1.25 V): [`set_cold`].
//! The SRAMs' write assist (`ARM_EMA_CTRL[12]`) is on at 950 mV and below, as
//! `exynos5410_set_ema_CA15` sets it (the IKS driver this phone's kernel uses never calls it;
//! its IKCS sibling does): switched on before the voltage falls to 950 mV or below, off after
//! it rises above.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::asv::Asv;
use crate::drivers::hsi2c;
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{BUCK_ARM, S2mps11};
use crate::{clock, cpu, mmio, soc};

const APLL_LOCK: usize = soc::CMU_BASE;
const APLL_CON0: usize = soc::CMU_BASE + 0x100;
const CLKSRC_CPU: usize = soc::CMU_BASE + 0x200;
const CLKMUX_STATCPU: usize = soc::CMU_BASE + 0x400;
const CLKDIV_CPU0: usize = soc::CMU_BASE + 0x500;
const CLKDIV_CPU1: usize = soc::CMU_BASE + 0x504;
const CLKDIV_STATCPU0: usize = soc::CMU_BASE + 0x600;
const CLKDIV_STATCPU1: usize = soc::CMU_BASE + 0x604;
/// `EXYNOS5410_ARM_EMA_CTRL`, and its write assist enable.
const ARM_EMA_CTRL: usize = soc::CMU_BASE + 0x1008;
const WAS_ENABLE: u32 = 1 << 12;
/// `EXYNOS5410_ARM_EMA_BASE_VOLT`: write assist at and below it.
const EMA_BASE_UV: u32 = 950_000;
/// `volt_offset` below 20 °C, and `LIMIT_COLD_VOLTAGE`.
const COLD_OFFSET_UV: u32 = 75_000;
const COLD_LIMIT_UV: u32 = 1_250_000;
/// The rate of `pll_safe_idx` (L12) of the A15s.
const PLL_SAFE_MHZ: u32 = 800;
/// Extra wait after a ramp up, in µs.
const RAMP_MARGIN_US: u64 = 5;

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

/// Why a rate or voltage was not set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// [`init`] (or [`kfcfreq::init`](crate::kfcfreq::init)) was not called, or this core is
    /// not a Cortex-A15.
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
    /// The PMIC did not answer. When the voltage had to rise first, the rate was not changed.
    Pmic(hsi2c::Error),
    /// [`raise_ceiling`]: this chip needs more than SBOOT's voltage at the rate (or the ASV
    /// table has none for it, or voltage scaling is off).
    NeedsVoltage {
        /// The rate asked for, in MHz.
        mhz: u32,
        /// What the ASV table gives it, in µV (0: nothing).
        microvolts: u32,
        /// SBOOT's voltage, in µV: the most ever set.
        boot_uv: u32,
    },
    /// The voltage read back is not the one written.
    VoltageMismatch {
        /// Written, in µV.
        wanted: u32,
        /// Read back, in µV.
        read: u32,
    },
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Self::Pmic(error)
    }
}

/// The highest rate allowed, in MHz; 0 before [`init`].
static CEILING_MHZ: AtomicU32 = AtomicU32::new(0);
/// Whether [`set_mhz`] sets the voltage too.
static SCALING: AtomicBool = AtomicBool::new(false);
/// SBOOT's `vdd_arm`, in µV, read by the first [`enable_voltage_scaling`]: the most ever set.
static BOOT_UV: AtomicU32 = AtomicU32::new(0);
/// The voltage last set or read, in µV.
static ARM_UV: AtomicU32 = AtomicU32::new(0);
/// Buck 2's ramp, µV per µs.
static RAMP_UV_PER_US: AtomicU32 = AtomicU32::new(6250);
/// [`set_cold`].
static COLD: AtomicBool = AtomicBool::new(false);
/// The voltage of each of [`LEVELS`], in µV.
static LEVEL_UV: [AtomicU32; LEVELS.len()] = [const { AtomicU32::new(0) }; LEVELS.len()];
/// What the ASV table gives each of [`LEVELS`], uncapped, in µV (0: nothing).
static LEVEL_ASV_UV: [AtomicU32; LEVELS.len()] = [const { AtomicU32::new(0) }; LEVELS.len()];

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
    /// `ARM_EMA_CTRL`.
    pub ema: u32,
}

/// Reads [`Registers`].
pub fn registers() -> Registers {
    Registers {
        apll_con0: mmio::read(APLL_CON0),
        clksrc: mmio::read(CLKSRC_CPU),
        div0: mmio::read(CLKDIV_CPU0),
        div1: mmio::read(CLKDIV_CPU1),
        ema: mmio::read(ARM_EMA_CTRL),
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

/// Sets the A15 cluster to `mhz`, one of [`LEVELS`] at or below the ceiling, with its voltage
/// once [`enable_voltage_scaling`] was called. All four A15 cores share the clock. Call it
/// from one core at a time.
pub fn set_mhz(mhz: u32) -> Result<(), Error> {
    let ceiling = ceiling_mhz();
    if ceiling == 0 {
        return Err(Error::NotInitialised);
    }
    let index = LEVELS.iter().position(|level| level.mhz == mhz).ok_or(Error::UnknownRate(mhz))?;
    if mhz > ceiling {
        return Err(Error::AboveCeiling { mhz, ceiling });
    }
    let new = &LEVELS[index];
    let old_pms = mmio::read(APLL_CON0) & PMS_MASK;
    let old_hz = arm_hz();
    let same_mp = old_pms >> 8 == new.pms >> 8 && mmio::read(CLKSRC_CPU) & SRC_CPU_MPLL == 0;
    let faster = new.mhz * 1_000_000 > old_hz;

    let scaling = voltage_scaling();
    let target_uv = LEVEL_UV[index].load(Ordering::Relaxed);
    let mpll_hz = clock::pll35xx_hz(clock::mpll_con0());
    let safe = !same_mp && new.mhz * 1_000_000 < mpll_hz && old_hz < mpll_hz;
    if scaling {
        if safe {
            set_voltage(level_uv(PLL_SAFE_MHZ).max(target_uv))?;
        } else if faster {
            set_voltage(target_uv)?;
        }
    }
    if faster {
        if same_mp {
            set_s(new)
        } else {
            relock(new)?
        }
        set_dividers(new)?;
    } else {
        set_dividers(new)?;
        if same_mp { set_s(new) } else { relock(new)? }
    }
    if scaling && (safe || !faster) {
        set_voltage(target_uv)?;
    }
    Ok(())
}

/// What [`enable_voltage_scaling`] found and set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scaling {
    /// SBOOT's `vdd_arm`, in µV: the most this module ever sets.
    pub boot_uv: u32,
    /// Buck 2's ramp, in µV per µs.
    pub ramp_uv_per_us: u32,
    /// The voltage now, for the current rate, in µV.
    pub now_uv: u32,
}

/// From now on [`set_mhz`] sets the voltage too: this chip's from `asv`, capped at SBOOT's.
/// Sets up the PMIC's bus, reads SBOOT's voltage (the first time) and the ramp, and sets the
/// current rate's voltage. After [`init`].
pub fn enable_voltage_scaling(asv: &Asv) -> Result<Scaling, Error> {
    if ceiling_mhz() == 0 {
        return Err(Error::NotInitialised);
    }
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let now = pmic.buck(BUCK_ARM)?.microvolts;
    let boot_uv = match BOOT_UV.load(Ordering::Relaxed) {
        0 => now,
        known => known,
    };
    let ramp = pmic.buck2_ramp_uv_per_us()?;
    BOOT_UV.store(boot_uv, Ordering::Relaxed);
    ARM_UV.store(now, Ordering::Relaxed);
    RAMP_UV_PER_US.store(ramp, Ordering::Relaxed);
    for ((slot, raw), level) in LEVEL_UV.iter().zip(&LEVEL_ASV_UV).zip(&LEVELS) {
        let uv = asv.arm_microvolts(level.mhz);
        raw.store(uv.unwrap_or(0), Ordering::Relaxed);
        slot.store(uv.unwrap_or(boot_uv).min(boot_uv), Ordering::Relaxed);
    }
    SCALING.store(true, Ordering::Relaxed);
    set_voltage(level_uv(nearest_mhz()))?;
    Ok(Scaling { boot_uv, ramp_uv_per_us: ramp, now_uv: arm_microvolts() })
}

/// Allows rates up to `mhz` (one of [`LEVELS`]), past SBOOT's, if this chip's voltage for
/// every level up to it (the ASV table's) is no more than SBOOT's: no voltage above SBOOT's is
/// ever set. The rate itself is not changed ([`set_mhz`]). After [`enable_voltage_scaling`].
/// Returns the ceiling. (Below 20 °C, [`set_cold`]'s offset is capped at SBOOT's voltage as
/// at every rate.)
pub fn raise_ceiling(mhz: u32) -> Result<u32, Error> {
    if ceiling_mhz() == 0 {
        return Err(Error::NotInitialised);
    }
    LEVELS.iter().position(|level| level.mhz == mhz).ok_or(Error::UnknownRate(mhz))?;
    let boot_uv = BOOT_UV.load(Ordering::Relaxed);
    for (raw, level) in LEVEL_ASV_UV.iter().zip(&LEVELS) {
        if level.mhz <= ceiling_mhz() || level.mhz > mhz {
            continue;
        }
        let microvolts = raw.load(Ordering::Relaxed);
        if !voltage_scaling() || microvolts == 0 || microvolts > boot_uv {
            return Err(Error::NeedsVoltage { mhz: level.mhz, microvolts, boot_uv });
        }
    }
    CEILING_MHZ.fetch_max(mhz, Ordering::Relaxed);
    Ok(ceiling_mhz())
}

/// Puts SBOOT's voltage back (at least what any allowed rate needs) and stops setting it. For
/// before a restart: the PMIC keeps its setting through one.
pub fn disable_voltage_scaling() -> Result<(), Error> {
    if !SCALING.swap(false, Ordering::Relaxed) {
        return Ok(());
    }
    let result = write_voltage(BOOT_UV.load(Ordering::Relaxed));
    if result.is_err() {
        SCALING.store(true, Ordering::Relaxed);
    }
    result
}

/// Whether [`set_mhz`] sets the voltage.
pub fn voltage_scaling() -> bool {
    SCALING.load(Ordering::Relaxed)
}

/// The voltage last set, in µV (0 before [`enable_voltage_scaling`]).
pub fn arm_microvolts() -> u32 {
    ARM_UV.load(Ordering::Relaxed)
}

/// The voltage scaling gives `mhz`, without the cold offset, in µV; 0 before
/// [`enable_voltage_scaling`] or for a rate not in [`LEVELS`].
pub fn level_uv(mhz: u32) -> u32 {
    LEVELS.iter().position(|level| level.mhz == mhz).map_or(0, |index| LEVEL_UV[index].load(Ordering::Relaxed))
}

/// Below 20 °C (the kernel's `COLD_TEMP`, on the coldest sensor): 75 mV more at every rate, at
/// most 1.25 V and never above SBOOT's voltage; on the A7 cluster too, when
/// [`kfcfreq`](crate::kfcfreq) scales its voltage. Sets the current rates' voltages again if
/// this changes them.
pub fn set_cold(cold: bool) -> Result<(), Error> {
    if COLD.swap(cold, Ordering::Relaxed) == cold {
        return Ok(());
    }
    let a15 = if voltage_scaling() { set_voltage(level_uv(nearest_mhz())) } else { Ok(()) };
    let a7 = crate::kfcfreq::refresh_voltage();
    a15.and(a7)
}

/// Whether [`set_cold`] holds.
pub fn cold() -> bool {
    COLD.load(Ordering::Relaxed)
}

/// The level nearest the current rate.
fn nearest_mhz() -> u32 {
    let mhz = (arm_hz() + 500_000) / 1_000_000;
    LEVELS.iter().min_by_key(|level| level.mhz.abs_diff(mhz)).map_or(0, |level| level.mhz)
}

/// Sets `microvolts` plus the cold offset, capped at SBOOT's voltage.
fn set_voltage(microvolts: u32) -> Result<(), Error> {
    let mut target = microvolts;
    if cold() && target <= COLD_LIMIT_UV {
        target = (target + COLD_OFFSET_UV).min(COLD_LIMIT_UV);
    }
    write_voltage(target.min(BOOT_UV.load(Ordering::Relaxed)))
}

/// Writes buck 2, with the write assist switched around it and a rise's ramp waited for.
fn write_voltage(target: u32) -> Result<(), Error> {
    let written = 600_000 + (target - 600_000) / 6250 * 6250;
    let now = ARM_UV.load(Ordering::Relaxed);
    if written == now {
        return Ok(());
    }
    if written <= EMA_BASE_UV {
        mmio::modify(ARM_EMA_CTRL, 0, WAS_ENABLE);
    }
    let buck = S2mps11::new().set_buck_voltage(BUCK_ARM, written)?;
    if buck.microvolts != written {
        return Err(Error::VoltageMismatch { wanted: written, read: buck.microvolts });
    }
    ARM_UV.store(written, Ordering::Relaxed);
    if written > now {
        let ramp = RAMP_UV_PER_US.load(Ordering::Relaxed).max(1);
        Mct::new().delay_us(u64::from((written - now).div_ceil(ramp)) + RAMP_MARGIN_US);
    }
    if written > EMA_BASE_UV {
        mmio::modify(ARM_EMA_CTRL, WAS_ENABLE, 0);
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

/// Waits up to `TIMEOUT_US` for `done`.
pub(crate) fn wait(what: &'static str, done: impl Fn() -> bool) -> Result<(), Error> {
    let mct = Mct::new();
    let begin = mct.micros();
    while !done() {
        if mct.micros() - begin > TIMEOUT_US {
            return Err(Error::Timeout(what));
        }
    }
    Ok(())
}
