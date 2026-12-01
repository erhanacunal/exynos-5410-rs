//! The Cortex-A7 cluster's clock (`kfcclk`, from KPLL) and, if asked, its voltage (`vdd_kfc`,
//! S2MPS11 BUCK6), changed as the vendor kernel changes them: [`cpufreq`](crate::cpufreq)'s
//! twin for the [`kfc`](crate::kfc) cluster.
//!
//! From `drivers/cpufreq/exynos5410-cpufreq.c`: the KPLL settings
//! (`exynos5410_kpll_pms_table_CA7`) and the `CLK_DIV_KFC0` dividers (`clkdiv_cpu0_5410_CA7`)
//! of each level, and `exynos5410_set_frequency_CA7`'s order: going down, the dividers first,
//! then the PLL; going up, the PLL first. When only KPLL's S changes, S is written in place;
//! otherwise the cores run from MPLL while KPLL relocks (`exynos5410_set_kpll_CA7`), with the
//! dividers of 800 MHz (`pll_safe_idx`, L5) meanwhile when both rates are above it.
//!
//! [`init`] records SBOOT's rate as the ceiling. Until [`enable_voltage_scaling`] the voltage
//! stays as SBOOT left it, and rates above SBOOT's are refused.
//!
//! With voltage scaling, each rate gets this chip's voltage from the kernel's ASV table
//! ([`Asv::kfc_microvolts`]), in `exynos_cpufreq_scale`'s order (as in `cpufreq`): raised before
//! a faster rate, lowered after a slower one, at least 800 MHz's while KPLL relocks between two
//! rates both below MPLL's. The ceiling rises to the kernel's highest A7 rate
//! (`max_support_idx_CA7`: 1200 MHz from chip revision 2.0, 600 before), whose voltage may be
//! above SBOOT's; never above `KFC_MAX_VOLT`. Below 20 °C ([`cpufreq::set_cold`]) the kernel's
//! 75 mV more apply here too (`get_limit_voltage` serves both clusters). The kernel has no
//! write assist switch for the A7s.
//!
//! The clock and the PMIC are the SoC's, not the cluster's: call these from an A15 core (the
//! A7 cores run without caches; see [`kfc`](crate::kfc)), the A7 cores running or not.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::asv::Asv;
use crate::cpufreq::{self, Error};
use crate::drivers::hsi2c;
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{BUCK_KFC, S2mps11};
use crate::{chipid, clock, cpu, kfc, mmio, soc};

const KPLL_LOCK: usize = soc::CMU_BASE + 0x2_8000;
const KPLL_CON0: usize = soc::CMU_BASE + 0x2_8100;
const CLKSRC_KFC: usize = soc::CMU_BASE + 0x2_8200;
const CLKMUX_STAT_KFC: usize = soc::CMU_BASE + 0x2_8400;
const CLKDIV_KFC0: usize = soc::CMU_BASE + 0x2_8500;
const CLKDIV_STAT_KFC0: usize = soc::CMU_BASE + 0x2_8600;

const PLL_LOCKED: u32 = 1 << 29;
const PMS_MASK: u32 = (0x3FF << 16) | (0x3F << 8) | 0x7;
/// `mout_cpu_kfc`: MPLL rather than `mout_kpll`.
const SRC_KFC_MPLL: u32 = 1 << 16;
const STAT_CORE_SHIFT: u32 = 16;
/// The fields of `CLK_DIV_KFC0` the kernel sets: KFC, ACLK, HPM, PCLK, KPLL.
const DIV_SHIFTS: [u32; 5] = [0, 4, 8, 20, 24];
/// `KFC_MAX_VOLT`, the most the kernel sets on `vdd_kfc`.
const KFC_MAX_UV: u32 = 1_312_500;
/// `volt_offset` below 20 °C, and `LIMIT_COLD_VOLTAGE`.
const COLD_OFFSET_UV: u32 = 75_000;
const COLD_LIMIT_UV: u32 = 1_250_000;
/// The rate of `pll_safe_idx` (L5) of the A7s.
const PLL_SAFE_MHZ: u32 = 800;
/// `max_support_idx_CA7`: L1 from chip revision 2.0, L7 before.
const KERNEL_MAX_MHZ: u32 = 1200;
const KERNEL_MAX_MHZ_REV1: u32 = 600;
/// Extra wait after a ramp up, in µs.
const RAMP_MARGIN_US: u64 = 5;

/// One rate of the A7 cluster.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Level {
    /// The rate, in MHz.
    pub mhz: u32,
    /// KPLL's M, P and S, as in `KPLL_CON0`.
    pub pms: u32,
    /// The `CLK_DIV_KFC0` fields, in the order of `DIV_SHIFTS`.
    pub div: [u8; 5],
}

const fn level(mhz: u32, m: u32, p: u32, s: u32, pclk: u8) -> Level {
    Level { mhz, pms: (m << 16) | (p << 8) | s, div: [0, 2, 7, pclk, 3] }
}

/// The kernel's levels L1 (1200 MHz) to L11 (200 MHz), fastest first; L0 (1300 MHz) the
/// kernel never uses. PCLK divides by 6 down to 800 MHz, 5 to 500, 4 below.
pub const LEVELS: [Level; 11] = [
    level(1200, 200, 2, 1, 5),
    level(1100, 275, 3, 1, 5),
    level(1000, 250, 3, 1, 5),
    level(900, 150, 2, 1, 5),
    level(800, 200, 3, 1, 5),
    level(700, 175, 3, 1, 4),
    level(600, 150, 3, 1, 4),
    level(500, 250, 3, 2, 4),
    level(400, 200, 3, 2, 3),
    level(300, 150, 3, 2, 3),
    level(200, 200, 3, 3, 3),
];

/// The highest rate allowed, in MHz; 0 before [`init`].
static CEILING_MHZ: AtomicU32 = AtomicU32::new(0);
/// SBOOT's rate, rounded down to a level: the ceiling without voltage scaling.
static BOOT_MHZ: AtomicU32 = AtomicU32::new(0);
/// Whether [`set_mhz`] sets the voltage too.
static SCALING: AtomicBool = AtomicBool::new(false);
/// SBOOT's `vdd_kfc`, in µV, read by the first [`enable_voltage_scaling`].
static BOOT_UV: AtomicU32 = AtomicU32::new(0);
/// The voltage last set or read, in µV.
static KFC_UV: AtomicU32 = AtomicU32::new(0);
/// Buck 6's ramp, µV per µs.
static RAMP_UV_PER_US: AtomicU32 = AtomicU32::new(6250);
/// The voltage of each of [`LEVELS`], in µV.
static LEVEL_UV: [AtomicU32; LEVELS.len()] = [const { AtomicU32::new(0) }; LEVELS.len()];

/// The registers that decide the rate, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registers {
    /// `KPLL_CON0`.
    pub kpll_con0: u32,
    /// `CLK_SRC_KFC`.
    pub clksrc: u32,
    /// `CLK_DIV_KFC0`.
    pub div: u32,
}

/// Reads [`Registers`].
pub fn registers() -> Registers {
    Registers { kpll_con0: mmio::read(KPLL_CON0), clksrc: mmio::read(CLKSRC_KFC), div: mmio::read(CLKDIV_KFC0) }
}

/// Records the current rate, rounded down to a level, as the ceiling. Returns it in MHz, or
/// `None` if not called from an A15 core or below every level.
pub fn init() -> Option<u32> {
    if !matches!(cpu::core_type(), cpu::CoreType::CortexA15) {
        return None;
    }
    Mct::new().start();
    let mhz = (kfc::kfc_hz() + 500_000) / 1_000_000;
    let boot = LEVELS.iter().find(|level| level.mhz <= mhz)?.mhz;
    BOOT_MHZ.store(boot, Ordering::Relaxed);
    let ceiling = if voltage_scaling() { boot.max(kernel_max_mhz()) } else { boot };
    CEILING_MHZ.store(ceiling, Ordering::Relaxed);
    Some(ceiling)
}

/// The ceiling, in MHz; 0 before [`init`].
pub fn ceiling_mhz() -> u32 {
    CEILING_MHZ.load(Ordering::Relaxed)
}

/// SBOOT's rate as [`init`] recorded it, in MHz.
pub fn boot_mhz() -> u32 {
    BOOT_MHZ.load(Ordering::Relaxed)
}

/// The kernel's highest A7 rate on this chip, in MHz.
pub fn kernel_max_mhz() -> u32 {
    if chipid::revision() >= chipid::REV_2_0 { KERNEL_MAX_MHZ } else { KERNEL_MAX_MHZ_REV1 }
}

/// The levels from the ceiling down.
pub fn allowed() -> impl Iterator<Item = &'static Level> {
    let ceiling = ceiling_mhz();
    LEVELS.iter().filter(move |level| level.mhz <= ceiling)
}

/// Sets the A7 cluster to `mhz`, one of [`LEVELS`] at or below the ceiling, with its voltage
/// once [`enable_voltage_scaling`] was called. All four A7 cores share the clock.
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
    let old_hz = kfc::kfc_hz();
    let on_mpll = mmio::read(CLKSRC_KFC) & SRC_KFC_MPLL != 0;
    let same_mp = (mmio::read(KPLL_CON0) & PMS_MASK) >> 8 == new.pms >> 8 && !on_mpll;
    let faster = new.mhz * 1_000_000 > old_hz;
    // `exynos5410_set_kpll_CA7` step 0: both above the safe rate.
    let both_above_safe = new.mhz > PLL_SAFE_MHZ && old_hz > PLL_SAFE_MHZ * 1_000_000;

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
            relock(new, both_above_safe)?
        }
        set_dividers(new)?;
    } else {
        set_dividers(new)?;
        if same_mp { set_s(new) } else { relock(new, both_above_safe)? }
    }
    if scaling && (safe || !faster) {
        set_voltage(target_uv)?;
    }
    Ok(())
}

/// What [`enable_voltage_scaling`] found and set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scaling {
    /// SBOOT's `vdd_kfc`, in µV.
    pub boot_uv: u32,
    /// Buck 6's ramp, in µV per µs.
    pub ramp_uv_per_us: u32,
    /// The voltage now, for the current rate, in µV.
    pub now_uv: u32,
    /// The ceiling now, in MHz.
    pub ceiling_mhz: u32,
}

/// From now on [`set_mhz`] sets the voltage too, this chip's from `asv`, and the ceiling is the
/// kernel's highest rate. Sets up the PMIC's bus, reads SBOOT's voltage (the first time) and
/// the ramp, and sets the current rate's voltage. After [`init`].
pub fn enable_voltage_scaling(asv: &Asv) -> Result<Scaling, Error> {
    if ceiling_mhz() == 0 {
        return Err(Error::NotInitialised);
    }
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let now = pmic.buck(BUCK_KFC)?.microvolts;
    let boot_uv = match BOOT_UV.load(Ordering::Relaxed) {
        0 => now,
        known => known,
    };
    let ramp = pmic.buck16_ramp_uv_per_us()?;
    BOOT_UV.store(boot_uv, Ordering::Relaxed);
    KFC_UV.store(now, Ordering::Relaxed);
    RAMP_UV_PER_US.store(ramp, Ordering::Relaxed);
    for (slot, level) in LEVEL_UV.iter().zip(&LEVELS) {
        // A rate the table lacks keeps SBOOT's voltage; none does.
        slot.store(asv.kfc_microvolts(level.mhz).unwrap_or(boot_uv).min(KFC_MAX_UV), Ordering::Relaxed);
    }
    SCALING.store(true, Ordering::Relaxed);
    set_voltage(level_uv(nearest_mhz()))?;
    let ceiling = boot_mhz().max(kernel_max_mhz());
    CEILING_MHZ.store(ceiling, Ordering::Relaxed);
    Ok(Scaling { boot_uv, ramp_uv_per_us: ramp, now_uv: kfc_microvolts(), ceiling_mhz: ceiling })
}

/// Back to SBOOT's rate if faster, then SBOOT's voltage, and stops setting it; the ceiling is
/// SBOOT's rate again. For before a restart: the PMIC keeps its setting through one.
pub fn disable_voltage_scaling() -> Result<(), Error> {
    if !voltage_scaling() {
        return Ok(());
    }
    let boot = boot_mhz();
    if kfc::kfc_hz() > boot * 1_000_000 {
        set_mhz(boot)?;
    }
    SCALING.store(false, Ordering::Relaxed);
    let result = write_voltage(BOOT_UV.load(Ordering::Relaxed));
    if result.is_err() {
        SCALING.store(true, Ordering::Relaxed);
    } else {
        CEILING_MHZ.store(boot, Ordering::Relaxed);
    }
    result
}

/// Whether [`set_mhz`] sets the voltage.
pub fn voltage_scaling() -> bool {
    SCALING.load(Ordering::Relaxed)
}

/// The voltage last set, in µV (0 before [`enable_voltage_scaling`]).
pub fn kfc_microvolts() -> u32 {
    KFC_UV.load(Ordering::Relaxed)
}

/// The voltage scaling gives `mhz`, without the cold offset, in µV; 0 before
/// [`enable_voltage_scaling`] or for a rate not in [`LEVELS`].
pub fn level_uv(mhz: u32) -> u32 {
    LEVELS.iter().position(|level| level.mhz == mhz).map_or(0, |index| LEVEL_UV[index].load(Ordering::Relaxed))
}

/// Sets the current rate's voltage again, for [`cpufreq::set_cold`].
pub(crate) fn refresh_voltage() -> Result<(), Error> {
    if !voltage_scaling() {
        return Ok(());
    }
    set_voltage(level_uv(nearest_mhz()))
}

/// The level nearest the current rate.
fn nearest_mhz() -> u32 {
    let mhz = (kfc::kfc_hz() + 500_000) / 1_000_000;
    LEVELS.iter().min_by_key(|level| level.mhz.abs_diff(mhz)).map_or(0, |level| level.mhz)
}

/// Sets `microvolts` plus the cold offset (`get_limit_voltage`).
fn set_voltage(microvolts: u32) -> Result<(), Error> {
    let mut target = microvolts;
    if cpufreq::cold() && target <= COLD_LIMIT_UV {
        target = (target + COLD_OFFSET_UV).min(COLD_LIMIT_UV);
    }
    write_voltage(target.min(KFC_MAX_UV))
}

/// Writes buck 6, waiting for a rise's ramp.
fn write_voltage(target: u32) -> Result<(), Error> {
    let written = 600_000 + (target - 600_000) / 6250 * 6250;
    let now = KFC_UV.load(Ordering::Relaxed);
    if written == now {
        return Ok(());
    }
    let buck = S2mps11::new().set_buck_voltage(BUCK_KFC, written)?;
    if buck.microvolts != written {
        return Err(Error::VoltageMismatch { wanted: written, read: buck.microvolts });
    }
    KFC_UV.store(written, Ordering::Relaxed);
    if written > now {
        let ramp = RAMP_UV_PER_US.load(Ordering::Relaxed).max(1);
        Mct::new().delay_us(u64::from((written - now).div_ceil(ramp)) + RAMP_MARGIN_US);
    }
    Ok(())
}

fn set_s(new: &Level) {
    mmio::modify(KPLL_CON0, 0x7, new.pms & 0x7);
}

/// `exynos5410_set_clkdiv_CA7`.
fn set_dividers(new: &Level) -> Result<(), Error> {
    let (mask, value) = DIV_SHIFTS.iter().zip(&new.div).fold((0u32, 0u32), |(mask, value), (&shift, &field)| {
        (mask | (7 << shift), value | (u32::from(field) << shift))
    });
    mmio::modify(CLKDIV_KFC0, mask, value);
    cpufreq::wait("CLK_DIV_STAT_KFC0", || mmio::read(CLKDIV_STAT_KFC0) & mask & 0x1111_1111 == 0)
}

/// `exynos5410_set_kpll_CA7`: the cores on MPLL, KPLL's new M, P and S, its lock, back to KPLL.
fn relock(new: &Level, both_above_safe: bool) -> Result<(), Error> {
    let safe = LEVELS.iter().find(|level| level.mhz == PLL_SAFE_MHZ).unwrap_or(new);
    if both_above_safe {
        set_dividers(safe)?;
    }
    let core_is = |value: u32| (mmio::read(CLKMUX_STAT_KFC) >> STAT_CORE_SHIFT) & 7 == value;
    mmio::modify(CLKSRC_KFC, 0, SRC_KFC_MPLL);
    cpufreq::wait("mout_cpu_kfc to MPLL", || core_is(2))?;
    let p = (new.pms >> 8) & 0x3F;
    mmio::write(KPLL_LOCK, p * 250);
    mmio::modify(KPLL_CON0, PMS_MASK, new.pms);
    cpufreq::wait("KPLL lock", || mmio::read(KPLL_CON0) & PLL_LOCKED != 0)?;
    mmio::modify(CLKSRC_KFC, SRC_KFC_MPLL, 0);
    cpufreq::wait("mout_cpu_kfc to KPLL", || core_is(1))?;
    if both_above_safe {
        set_dividers(new)?;
    }
    Ok(())
}
