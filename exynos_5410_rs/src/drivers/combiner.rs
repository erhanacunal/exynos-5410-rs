//! The interrupt combiner: 32 groups of up to 8 sources, each group one GIC SPI.
//!
//! As the vendor kernel's `mach-exynos/common.c` (`combiner_init`, `combiner_cascade_irq`,
//! `exynos5_init_irq`): group `n` raises SPI `n` (GIC ID `32 + n`); four groups share a block
//! of registers at `COMBINER + n / 4 * 0x10`, each with a byte at bit `n % 4 * 8`:
//! `ENABLE_SET` (+0x0), `ENABLE_CLEAR` (+0x4), `INT_STATUS` (+0xC, the enabled sources that are
//! asserting). A source is cleared at its own block; the combiner only forwards it.
//!
//! Among the groups: 23-31 carry the external interrupts EINT0-15 of GPX0 and GPX1
//! ([`eint`](crate::drivers::eint)) and the MCT's global comparators (`irqs.h:434-463`).

use crate::{mmio, soc};

const ENABLE_SET: usize = 0x0;
const ENABLE_CLEAR: usize = 0x4;
const INT_STATUS: usize = 0xC;

/// Groups.
pub const GROUPS: u8 = 32;

fn block(group: u8) -> usize {
    soc::COMBINER_BASE + (group as usize / 4) * 0x10
}

fn bit(group: u8, source: u8) -> u32 {
    1 << ((group as u32 % 4) * 8 + source as u32)
}

/// GIC interrupt ID of `group`.
pub const fn gic_irq(group: u8) -> u16 {
    32 + group as u16
}

/// Lets `source` (0-7) of `group` through to the GIC.
///
/// # Panics
///
/// If `group` or `source` is out of range.
pub fn enable(group: u8, source: u8) {
    assert!(group < GROUPS && source < 8);
    mmio::write(block(group) + ENABLE_SET, bit(group, source));
}

/// Stops `source` of `group`.
pub fn disable(group: u8, source: u8) {
    assert!(group < GROUPS && source < 8);
    mmio::write(block(group) + ENABLE_CLEAR, bit(group, source));
}

/// Disables every source of every group, as `combiner_init` does.
pub fn disable_all() {
    for first in (0..GROUPS).step_by(4) {
        mmio::write(block(first) + ENABLE_CLEAR, u32::MAX);
    }
}

/// The enabled sources of `group` that are asserting, one bit each.
pub fn status(group: u8) -> u8 {
    assert!(group < GROUPS);
    (mmio::read(block(group) + INT_STATUS) >> ((group as u32 % 4) * 8)) as u8
}

/// The enabled sources of `group`, one bit each (`ENABLE_SET` reads back the enables).
pub fn enabled(group: u8) -> u8 {
    assert!(group < GROUPS);
    (mmio::read(block(group) + ENABLE_SET) >> ((group as u32 % 4) * 8)) as u8
}
