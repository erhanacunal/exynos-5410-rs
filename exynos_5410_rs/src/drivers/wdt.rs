//! The watchdog: resets the chip if it is not fed in time. Meant as a safety net for tests that
//! may hang the bus.
//!
//! From the vendor kernel: `plat-samsung/include/plat/regs-watchdog.h` (`WTCON`, `WTDAT`,
//! `WTCNT`), `mach-exynos/pmu.c` (`exynos_pmu_init`: `EXYNOS5410_SYS_WDTRESET` cleared in
//! `AUTOMATIC_WDT_RESET_DISABLE` and `MASK_WDT_RESET_REQUEST`, else the PMU ignores the
//! watchdog), `clock-exynos5410.c` ("watchdog": `aclk_66`, `CLKGATE_IP_PERIS` bit 19).
//!
//! The counter runs from `aclk_66` / 256 / 128; `aclk_66` is taken as 66 MHz, so timeouts are
//! approximate. 16 bits of count give at most about 32 s.
//!
//! Where the bootloader goes after the reset is set beforehand with
//! [`pmu::set_boot_mode`](crate::drivers::pmu::set_boot_mode).

use crate::{mmio, soc};

const WTCON: usize = soc::WDT_BASE;
const WTDAT: usize = soc::WDT_BASE + 0x4;
const WTCNT: usize = soc::WDT_BASE + 0x8;
const WTCON_RSTEN: u32 = 1 << 0;
const WTCON_ENABLE: u32 = 1 << 5;
const WTCON_DIV128: u32 = 3 << 3;
const PRESCALE: u32 = 255;

const AUTOMATIC_WDT_RESET_DISABLE: usize = soc::PMU_BASE + 0x408;
const MASK_WDT_RESET_REQUEST: usize = soc::PMU_BASE + 0x40C;
const SYS_WDTRESET: u32 = 1 << 0;

const CLKGATE_IP_PERIS: usize = soc::CMU_BASE + 0x10960;
const GATE_WDT: u32 = 1 << 19;

/// The counter's rate, Hz: 66 MHz / 256 / 128.
const TICK_HZ: u32 = 66_000_000 / (PRESCALE + 1) / 128;

/// Starts the watchdog: the chip resets in about `ms` milliseconds (at most about 32 s) unless
/// [`feed`] or [`stop`] comes first.
pub fn start(ms: u32) {
    mmio::modify(CLKGATE_IP_PERIS, 0, GATE_WDT);
    mmio::modify(AUTOMATIC_WDT_RESET_DISABLE, SYS_WDTRESET, 0);
    mmio::modify(MASK_WDT_RESET_REQUEST, SYS_WDTRESET, 0);
    mmio::write(WTCON, 0);
    let count = (u64::from(ms) * u64::from(TICK_HZ) / 1000).clamp(1, 0xFFFF) as u32;
    mmio::write(WTDAT, count);
    mmio::write(WTCNT, count);
    mmio::write(WTCON, (PRESCALE << 8) | WTCON_DIV128 | WTCON_ENABLE | WTCON_RSTEN);
}

/// Starts the count again from the timeout given to [`start`].
pub fn feed() {
    mmio::write(WTCNT, mmio::read(WTDAT));
}

/// Stops the watchdog.
pub fn stop() {
    mmio::write(WTCON, 0);
}
