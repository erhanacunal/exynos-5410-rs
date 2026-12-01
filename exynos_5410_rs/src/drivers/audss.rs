//! The audio subsystem ("MAU", `pd-maudio`): its power domain. I2S0, its clocks and its pins
//! (GPZ, [`gpio::GPZ`](crate::drivers::gpio::GPZ)) are inside it; while it is off their
//! registers must not be touched.
//!
//! From the vendor kernel: `mach-exynos/pm_domains.c` (`exynos5_pd_maudio`,
//! `exynos_pd_power`: `INT_LOCAL_PWR_EN` in the configuration register, the status at +4
//! followed for up to 1 ms; after power-on the pads' retention released through
//! `PAD_RET_MAUDIO_OPTION`; before power-off `PAD_RETENTION_MAU_SYS_PWR_REG` cleared) and
//! `include/mach/regs-pmu.h`.

use crate::drivers::mct::Mct;
use crate::{mmio, soc};

/// `EXYNOS5_MAU_CONFIGURATION`; +4 is its status.
const MAU_CONFIGURATION: usize = soc::PMU_BASE + 0x40C0;
const MAU_STATUS: usize = MAU_CONFIGURATION + 4;
/// `EXYNOS_INT_LOCAL_PWR_EN`.
const LOCAL_PWR_EN: u32 = 0x7;
/// `EXYNOS_PAD_RET_MAUDIO_OPTION` and the value written after power-on (bit 28, release the
/// pads from retention).
const PAD_RET_MAUDIO_OPTION: usize = soc::PMU_BASE + 0x3028;
const PAD_RET_RELEASE: u32 = 1 << 28;
/// `EXYNOS5_PAD_RETENTION_MAU_SYS_PWR_REG`, cleared before power-off.
const PAD_RETENTION_MAU_SYS_PWR_REG: usize = soc::PMU_BASE + 0x1204;
/// How long the status may take to follow, µs (`exynos_pd_power`: "Wait max 1ms").
const TIMEOUT_US: u64 = 1000;

/// The power domain's registers, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// The configuration register: [`LOCAL_PWR_EN`] while asked on.
    pub configuration: u32,
    /// The status register: 7 while on, 0 while off.
    pub status: u32,
    /// `PAD_RET_MAUDIO_OPTION`.
    pub pad_retention_option: u32,
}

impl Power {
    /// Whether the domain is on.
    pub const fn is_on(&self) -> bool {
        self.status & LOCAL_PWR_EN == LOCAL_PWR_EN
    }
}

/// Reads the power domain's state, changing nothing.
pub fn power() -> Power {
    Power {
        configuration: mmio::read(MAU_CONFIGURATION),
        status: mmio::read(MAU_STATUS),
        pad_retention_option: mmio::read(PAD_RET_MAUDIO_OPTION),
    }
}

/// Switches the power domain on or off and waits for its status. Returns the state after, or
/// as it was when the wait gave up.
pub fn set_power(on: bool) -> Result<Power, Power> {
    if !on {
        mmio::write(PAD_RETENTION_MAU_SYS_PWR_REG, 0);
    }
    let want = if on { LOCAL_PWR_EN } else { 0 };
    mmio::write(MAU_CONFIGURATION, want);
    let mct = Mct::new();
    let start = mct.micros();
    while mmio::read(MAU_STATUS) & LOCAL_PWR_EN != want {
        if mct.micros() - start > TIMEOUT_US {
            return Err(power());
        }
    }
    if on {
        mmio::write(PAD_RET_MAUDIO_OPTION, PAD_RET_RELEASE);
    }
    Ok(power())
}
