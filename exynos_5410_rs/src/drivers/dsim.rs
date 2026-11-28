//! DSIM1, the MIPI DSI master that drives the panel: register access, read-only for now.
//!
//! The bootloader leaves it running in video mode, 4 data lanes (board file
//! `mach-exynos/board-universal5410-display.c`, `dsim_info`). Offsets:
//! `plat-samsung/include/plat/regs-mipidsim.h`.

use crate::{mmio, soc};

/// The registers from `STATUS` to `PHYACCHR`, by name and offset.
pub const REGISTERS: [(&str, usize); 22] = [
    ("STATUS", 0x00),
    ("SWRST", 0x04),
    ("CLKCTRL", 0x08),
    ("TIMEOUT", 0x0C),
    ("CONFIG", 0x10),
    ("ESCMODE", 0x14),
    ("MDRESOL", 0x18),
    ("MVPORCH", 0x1C),
    ("MHPORCH", 0x20),
    ("MSYNC", 0x24),
    ("SDRESOL", 0x28),
    ("INTSRC", 0x2C),
    ("INTMSK", 0x30),
    ("PKTHDR", 0x34),
    ("PAYLOAD", 0x38),
    ("RXFIFO", 0x3C),
    ("FIFOTHLD", 0x40),
    ("FIFOCTRL", 0x44),
    ("MEMACCHR", 0x48),
    ("PLLCTRL", 0x4C),
    ("PLLTMR", 0x50),
    ("PHYACCHR", 0x54),
];

/// Reads the register at `offset`. Not for `PKTHDR`, `PAYLOAD` and `RXFIFO`, whose access
/// changes the FIFOs: [`REGISTERS`] lists them for completeness.
pub fn read(offset: usize) -> u32 {
    mmio::read(soc::DSIM1_BASE + offset)
}

/// Whether reading the register at `offset` has no side effect.
pub fn is_plain(offset: usize) -> bool {
    !matches!(offset, 0x34 | 0x38 | 0x3C)
}

/// `MDRESOL`: the main display's resolution, (width, height). `s5p_mipi_dsi_lowlevel.c`
/// `s5p_mipi_dsi_set_main_disp_resol`: width in bits 0-10, height in bits 16-26, bit 31
/// `MAIN_STAND_BY`.
pub fn resolution() -> (u32, u32) {
    let value = read(0x18);
    (value & 0x7FF, (value >> 16) & 0x7FF)
}
