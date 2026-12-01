//! The thermal management units: four temperature sensors in the SoC, read in degrees Celsius.
//!
//! The vendor kernel's driver is `drivers/thermal/exynos_thermal.c` (registers in
//! `mach-exynos/include/mach/regs-tmu.h`), set up by `board-universal5410-power.c`
//! (`exynos5_tmu_data`, the `CONFIG_ARM_EXYNOS_IKS_CPUFREQ` variant): one-point trimming with
//! a fallback trim of 55, gain 5, reference voltage 16, noise cancelling mode 4. The 5410 has
//! four instances (`dev-tmu.c` `tmu_resource_5410`, `map.h:72,86-88`), each 16 KiB, each with
//! its own trim; the kernel reports the hottest.
//!
//! [`Tmu::init`] does what `exynos_tmu_initialize` and `exynos_tmu_control(on)` do: reload and
//! read the trim, write the rising thresholds (the kernel's 80, 85, 110 and 115 °C), clear the
//! interrupts, then start the sensor with the thermal trip enabled. The trip is the hardware's
//! last resort: past the fourth threshold (115 °C) the PMU turns the chip off. Interrupts stay
//! off; [`Tmu::celsius`] is polled.

use crate::{mmio, soc};

/// The base addresses of the four sensors: `EXYNOS5_PA_TMU` and `EXYNOS5410_PA_TMU1..3`.
pub const BASES: [usize; 4] = [0x1006_0000, 0x1006_4000, 0x1006_8000, 0x1006_C000];
/// How many sensors there are.
pub const COUNT: usize = BASES.len();

const TRIMINFO: usize = 0x00;
const TRIMINFO_CON: usize = 0x14;
const CONTROL: usize = 0x20;
const STATUS: usize = 0x28;
const CURRENT_TEMP: usize = 0x40;
const THD_TEMP_RISE: usize = 0x50;
const THD_TEMP_FALL: usize = 0x54;
const INTEN: usize = 0x70;
const INTSTAT: usize = 0x74;
const INTCLEAR: usize = 0x78;

const TRIMINFO_RELOAD: u32 = 1;
/// `EXYNOS_TMU_CORE_ON`: bits 0-1 both set.
const CORE_ON: u32 = 3;
/// `EXYNOS_THERM_TRIP_EN`.
const TRIP_EN: u32 = 1 << 12;
const REFERENCE_VOLTAGE: u32 = 16 << 24;
const GAIN: u32 = 5 << 8;
/// `noise_cancel_mode` 4 at `EXYNOS5_TMU_TRIP_MODE_SHIFT`: the trip compares the current and
/// the last four samples.
const NOISE_CANCEL: u32 = 4 << 13;
/// `EXYNOS5_MUX_ADDR_VALUE` at `EXYNOS5_MUX_ADDR_SHIFT`.
const MUX_ADDR: u32 = 6 << 20;
/// `EXYNOS5_TMU_CLEAR_RISE_INT | EXYNOS5_TMU_CLEAR_FALL_INT`.
const CLEAR_ALL: u32 = 0x111 | (0x111 << 16);

/// The board's `efuse_value`, used when a sensor's own trim is out of range.
pub const FALLBACK_TRIM: u8 = 55;
/// `EFUSE_MIN_VALUE`, `EFUSE_MAX_VALUE` (`mach/tmu.h`).
const TRIM_RANGE: core::ops::RangeInclusive<u8> = 16..=76;
/// The codes the kernel accepts from an Exynos 5 sensor (`code_to_temp`).
const CODE_RANGE: core::ops::RangeInclusive<u8> = 31..=146;
/// The rising thresholds in °C: `trigger_levels[0..4]`. The fourth is the hardware trip.
pub const THRESHOLDS: [u8; 4] = [80, 85, 110, 115];

/// `EXYNOS5_CLKGATE_IP_PERIS` bit 21, `tmu_apbif` (`clock-exynos5410.c`).
const CLKGATE_IP_PERIS: usize = soc::CMU_BASE + 0x1_0960;
const CLKGATE_TMU: u32 = 1 << 21;

/// One sensor's registers as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registers {
    /// `TRIMINFO`.
    pub triminfo: u32,
    /// `TMU_CON`.
    pub control: u32,
    /// `TMU_STATUS`: nonzero when the sensor is ready.
    pub status: u32,
    /// `CURRENT_TEMP`, the raw code.
    pub code: u8,
    /// `THD_TEMP_RISE`.
    pub rise: u32,
    /// `INTEN`.
    pub inten: u32,
    /// `INTSTAT`.
    pub intstat: u32,
}

/// The four sensors, with the trim each converts by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tmu {
    trims: [u8; COUNT],
}

impl Default for Tmu {
    fn default() -> Self {
        Self::new()
    }
}

/// The trim the kernel uses for a `TRIMINFO` value: its low byte if within the fuse range and
/// the second byte (the 85 °C point, unused in one-point trimming) is zero, else
/// [`FALLBACK_TRIM`].
pub fn trim_of(triminfo: u32) -> u8 {
    let first = triminfo as u8;
    let second = (triminfo >> 8) as u8;
    if TRIM_RANGE.contains(&first) && second == 0 { first } else { FALLBACK_TRIM }
}

/// °C from a code with one-point trimming (`code_to_temp`): `code - trim + 25`, or `None` for a
/// code outside what the sensor gives.
pub fn code_to_celsius(code: u8, trim: u8) -> Option<i32> {
    CODE_RANGE.contains(&code).then(|| i32::from(code) - i32::from(trim) + 25)
}

/// The code for a temperature (`temp_to_code`): `celsius + trim - 25`.
pub fn celsius_to_code(celsius: u8, trim: u8) -> u8 {
    (i32::from(celsius) + i32::from(trim) - 25).clamp(0, 255) as u8
}

impl Tmu {
    /// The sensors, converting with [`FALLBACK_TRIM`] until [`init`](Self::init) reads the
    /// trims.
    pub const fn new() -> Self {
        Self { trims: [FALLBACK_TRIM; COUNT] }
    }

    /// The registers of sensor `index` as they are, without changing anything (but the clock
    /// gate, opened if closed).
    pub fn registers(index: usize) -> Registers {
        ungate();
        let base = BASES[index];
        Registers {
            triminfo: mmio::read(base + TRIMINFO),
            control: mmio::read(base + CONTROL),
            status: mmio::read(base + STATUS),
            code: mmio::read8(base + CURRENT_TEMP),
            rise: mmio::read(base + THD_TEMP_RISE),
            inten: mmio::read(base + INTEN),
            intstat: mmio::read(base + INTSTAT),
        }
    }

    /// Sets each sensor up as the kernel does and starts it. Returns the sensors that were not
    /// ready (`TMU_STATUS` 0, which the kernel treats as busy and leaves alone) as a bit mask;
    /// they are left as they were.
    pub fn init(&mut self) -> u8 {
        ungate();
        let mut busy = 0;
        for (index, &base) in BASES.iter().enumerate() {
            if mmio::read8(base + STATUS) == 0 {
                busy |= 1 << index;
                continue;
            }
            mmio::write(base + TRIMINFO_CON, TRIMINFO_RELOAD);
            let trim = trim_of(mmio::read(base + TRIMINFO));
            self.trims[index] = trim;
            let rise =
                THRESHOLDS.iter().rev().fold(0, |word, &level| (word << 8) | u32::from(celsius_to_code(level, trim)));
            mmio::write(base + THD_TEMP_RISE, rise);
            mmio::write(base + THD_TEMP_FALL, 0);
            mmio::write(base + INTCLEAR, CLEAR_ALL);
            mmio::write(base + INTEN, 0);
            mmio::write(base + CONTROL, REFERENCE_VOLTAGE | GAIN | NOISE_CANCEL | MUX_ADDR | CORE_ON | TRIP_EN);
        }
        busy
    }

    /// The trim sensor `index` converts with.
    pub fn trim(&self, index: usize) -> u8 {
        self.trims[index]
    }

    /// Sensor `index`'s temperature in °C, or `None` if its code is out of range (not sampled
    /// yet, or not running).
    pub fn celsius(&self, index: usize) -> Option<i32> {
        code_to_celsius(mmio::read8(BASES[index] + CURRENT_TEMP), self.trims[index])
    }

    /// All four, as [`celsius`](Self::celsius).
    pub fn all(&self) -> [Option<i32>; COUNT] {
        core::array::from_fn(|index| self.celsius(index))
    }

    /// The hottest sensor's temperature, as the kernel reports it, or `None` if none reads.
    pub fn hottest(&self) -> Option<i32> {
        self.all().into_iter().flatten().max()
    }

    /// The coldest sensor's temperature, which the kernel's cold check uses, or `None`.
    pub fn coldest(&self) -> Option<i32> {
        self.all().into_iter().flatten().min()
    }
}

fn ungate() {
    if mmio::read(CLKGATE_IP_PERIS) & CLKGATE_TMU == 0 {
        mmio::modify(CLKGATE_IP_PERIS, 0, CLKGATE_TMU);
    }
}
