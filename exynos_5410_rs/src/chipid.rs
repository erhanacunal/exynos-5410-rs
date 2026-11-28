//! The chip ID block: which SoC this is, and its revision.
//!
//! `plat-samsung/cpu.c:56`: the first word holds the product ID, its low byte the revision
//! (`samsung_rev()`); `plat-samsung/include/plat/cpu.h:46` `EXYNOS5410_SOC_ID` = 0xE5410000.

use crate::{mmio, soc};

/// The product ID of the Exynos 5410, in the bits `EXYNOS5_SOC_MASK` keeps.
pub const EXYNOS5410_ID: u32 = 0xE541_0000;
/// `cpu.h:150-153` `EXYNOS5410_REV_0`..`REV_2_3`: major in the high nibble, minor in the low.
pub const REV_0: u8 = 0x00;
/// Revision 1.0, from which on the PMU numbers the clusters' cores the other way round.
pub const REV_1_0: u8 = 0x10;
/// Revision 2.0.
pub const REV_2_0: u8 = 0x20;
/// Revision 2.3.
pub const REV_2_3: u8 = 0x23;

/// The raw first word of the block.
pub fn product_id() -> u32 {
    mmio::read(soc::CHIPID_BASE)
}

/// Whether this is an Exynos 5410 (`EXYNOS5_SOC_MASK` = 0xFFFFF000).
pub fn is_exynos5410() -> bool {
    product_id() & 0xFFFF_F000 == EXYNOS5410_ID
}

/// The revision byte: [`REV_1_0`] and so on.
pub fn revision() -> u8 {
    product_id() as u8
}
