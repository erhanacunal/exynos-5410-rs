//! Identity-mapped MMU with the caches on, and cache maintenance.
//!
//! The translation table is built at compile time and lives in `.rodata`. It is never written
//! at run time, so it needs no cache maintenance; table walks are non-cacheable (`TTBR0`
//! attributes 0) and read it straight from DRAM.
//!
//! Virtual addresses equal physical ones, in 1 MiB sections (short descriptors):
//!
//! | Range | Mapping | Reason |
//! |---|---|---|
//! | `0x0000_0000..0x0010_0000` | fault | catches null pointers (iROM is there) |
//! | `0x0010_0000..0x2000_0000` | Device, execute-never | SYSRAM and peripherals; never speculated |
//! | `0x2000_0000..0x4000_0000` | fault | [`USER_START`]..[`USER_END`]: a process's pages, in its own table (`user`) |
//! | DRAM, `0x4000_0000..0xBFD0_0000` | Normal, write-back write-allocate, Shareable | [`soc::DRAM_BASE`] to [`soc::DRAM_NS_END`] |
//! | `0xBFD0_0000..0xC000_0000` | fault | not in the ATAGS: the secure world's; never speculated into |
//! | `0xC000_0000`, 1 GiB | Normal, non-cacheable, execute-never | [`DRAM_UNCACHED`]: the start of DRAM again |
//!
//! Every section is for privileged code only (AP 01): user mode reaches nothing here, only the
//! pages a process's table maps in the user window, domain [`USER_DOMAIN`].
//!
//! # Caches on the Exynos 5410
//!
//! Each core has its L1 caches; each cluster has an L2 cache inside the cluster, turned on by
//! the same `SCTLR.C` (no PL310 as on the Exynos 4). Within a cluster the cores' L1 caches are
//! kept coherent by the cluster's own logic once `ACTLR.SMP` is set; between the clusters only
//! through the CCI-400, which this crate leaves as the firmware set it. So everything here,
//! [`smp`](crate::smp) included, stays on the boot cluster.
//!
//! - Maintenance by address (`DCCMVAC`, `DCIMVAC`, `DCCIMVAC` to the Point of Coherency) acts on
//!   the L1 and the L2 together: [`clean_dcache_range`] and the like are all a device needs.
//! - Maintenance by set and way acts on one level of one core: [`clean_dcache_all`] and
//!   [`flush_dcache_all`] walk all levels, as Linux's `v7_flush_dcache_all` does, for when one
//!   core leaves the caches with the others stopped.

use core::arch::{asm, global_asm};

use crate::{cpu, soc};

pub(crate) const SECTION_SIZE: usize = 1 << 20;
pub(crate) const TABLE_ENTRIES: usize = 4096;

/// The user window's start: a process's pages are mapped from here, in its own table. No SFR of
/// the SoC is in `USER_START..USER_END` (they end below `0x1500_0000`); the kernel's table
/// leaves it unmapped.
pub const USER_START: usize = 0x2000_0000;
/// The user window's end, the start of DRAM: 512 MiB of addresses for a process.
pub const USER_END: usize = 0x4000_0000;
/// The domain of the user window's tables. The kernel's sections are domain 0.
pub const USER_DOMAIN: u32 = 1;
/// `DACR` while privileged code runs: domain 0 client, the user window's domain no access, so
/// the kernel can neither touch nor run a user page by mistake (besides the PXN of the user
/// window's tables, `user`: the A15 has no PAN). `__exynos_mmu_on` sets it, `startup.s` again
/// on every exception from user mode.
pub const DACR_KERNEL: u32 = 0b01;
/// `DACR` while user mode runs: both domains client, the descriptors' AP deciding.
pub const DACR_USER: u32 = 0b01 | (0b01 << (2 * USER_DOMAIN));

const _: () = assert!(USER_END == soc::DRAM_BASE && USER_START.is_multiple_of(SECTION_SIZE));

/// Where the start of DRAM shows a second time, without the caches: a read there gets what
/// DRAM holds, whatever the caches hold for the same address. Do not write there what the
/// cached view also uses.
pub const DRAM_UNCACHED: usize = 0xC000_0000;
/// How much of DRAM it covers, from [`soc::DRAM_BASE`]: up to the top of the address space.
pub const DRAM_UNCACHED_SIZE: usize = 1 << 30;

const _: () = assert!(DRAM_UNCACHED >= soc::DRAM_BASE + soc::DRAM_SIZE && DRAM_UNCACHED_SIZE <= soc::DRAM_SIZE);
const _: () = assert!(DRAM_UNCACHED as u64 + DRAM_UNCACHED_SIZE as u64 <= 1 << 32);

/// The uncached address of a DRAM address, if [`DRAM_UNCACHED`] covers it.
pub const fn uncached(address: usize) -> Option<usize> {
    if address >= soc::DRAM_BASE && address < soc::DRAM_BASE + DRAM_UNCACHED_SIZE {
        Some(address - soc::DRAM_BASE + DRAM_UNCACHED)
    } else {
        None
    }
}

// Section descriptor bits: vendor kernel `arch/arm/include/asm/pgtable-2level-hwdef.h`.
const SECT: u32 = 2;
const SECT_B: u32 = 1 << 2;
const SECT_C: u32 = 1 << 3;
const SECT_XN: u32 = 1 << 4;
/// `PMD_SECT_AP_WRITE` alone: AP 01, read and write at PL1, no access from user mode
/// (ARMv7-A ARM, B3.7.1, with `SCTLR.AFE` 0). Domain 0.
const SECT_AP_PRIV: u32 = 1 << 10;
const SECT_TEX1: u32 = 1 << 12;
const SECT_S: u32 = 1 << 16;

/// TEX 0, C 0, B 1: Shareable Device.
const DEVICE: u32 = SECT | SECT_AP_PRIV | SECT_B | SECT_XN;
/// TEX 1, C 1, B 1: Normal, inner and outer write-back write-allocate (`PMD_SECT_WBWA`).
const NORMAL_WBWA: u32 = SECT | SECT_AP_PRIV | SECT_TEX1 | SECT_C | SECT_B | SECT_S;
/// TEX 1, C 0, B 0: Normal, non-cacheable.
const NORMAL_UNCACHED: u32 = SECT | SECT_AP_PRIV | SECT_TEX1 | SECT_S | SECT_XN;

const _: () = assert!(soc::DRAM_BASE.is_multiple_of(SECTION_SIZE) && soc::DRAM_NS_END.is_multiple_of(SECTION_SIZE));
const _: () = assert!(soc::DRAM_NS_END <= soc::DRAM_BASE + soc::DRAM_SIZE);

const SCTLR_M: u32 = 1 << 0;
const SCTLR_C: u32 = 1 << 2;

// TTBR0 base alignment: the table has 2^12 entries of 4 bytes, for TTBCR.N = 0.
#[repr(C, align(16384))]
struct TranslationTable([u32; TABLE_ENTRIES]);

const fn build_table() -> TranslationTable {
    let mut entries = [0; TABLE_ENTRIES];
    let dram_start = soc::DRAM_BASE / SECTION_SIZE;
    let dram_end = soc::DRAM_NS_END / SECTION_SIZE;
    let mut index = 1;
    while index < dram_end {
        let attributes = if index < dram_start { DEVICE } else { NORMAL_WBWA };
        if index < USER_START / SECTION_SIZE || index >= USER_END / SECTION_SIZE {
            entries[index] = (index * SECTION_SIZE) as u32 | attributes;
        }
        index += 1;
    }
    let alias_start = DRAM_UNCACHED / SECTION_SIZE;
    let mut section = 0;
    while section < DRAM_UNCACHED_SIZE / SECTION_SIZE {
        entries[alias_start + section] = (soc::DRAM_BASE + section * SECTION_SIZE) as u32 | NORMAL_UNCACHED;
        section += 1;
    }
    TranslationTable(entries)
}

static TABLE: TranslationTable = build_table();

/// The kernel's translation table: what every core's `TTBR0` holds while no process's table is
/// active, and what a process's table starts as a copy of.
#[cfg(feature = "user")]
pub(crate) fn kernel_table() -> &'static [u32; TABLE_ENTRIES] {
    &TABLE.0
}

// Read by `__exynos_mmu_on` while the MMU is off. A `sym` operand keeps the table alive
// through LTO, and the table never changes, so this needs no coherency.
global_asm!(
    ".pushsection .rodata.exynos_mmu_table_addr, \"a\", %progbits",
    ".p2align 2",
    ".global __exynos_mmu_table_addr",
    "__exynos_mmu_table_addr:",
    ".word {table}",
    ".popsection",
    table = sym TABLE,
);

/// Whether the MMU is on.
pub fn is_enabled() -> bool {
    cpu::read_sctlr() & SCTLR_M != 0
}

/// Turns on the MMU, the data and instruction caches (L1 and the cluster's L2) and branch
/// prediction on this core. Core 0 only: [`smp::start_cpu`](crate::smp::start_cpu) does this
/// for the others.
///
/// First invalidates every level of the data caches by set and way: whatever they hold dates
/// from before this program, which has written DRAM directly since. Does nothing if the MMU or
/// the data cache is already on: invalidating then would discard dirty data.
///
/// # Panics
///
/// If `ACTLR.SMP` cannot be set from the Non-secure world.
pub fn enable() {
    if cpu::read_sctlr() & (SCTLR_M | SCTLR_C) != 0 {
        return;
    }
    let failed: u32;
    // SAFETY: the caches are off, so the set/way invalidate loses nothing of this program's;
    // it only touches registers, which the push and pop around it keep (the stack is in DRAM,
    // written and read directly with the caches off). The mapping is the identity for all code
    // and data, so execution and every live pointer carry on across the switch. Not `nomem`:
    // this changes how later memory accesses behave.
    unsafe {
        asm!(
            "push {{r4-r11}}",
            "bl __exynos_dcache_inv_all",
            "pop {{r4-r11}}",
            "bl __exynos_mmu_on",
            lateout("r0") failed,
            out("r1") _,
            out("r2") _,
            out("r3") _,
            out("r12") _,
            out("lr") _,
        );
    }
    assert!(failed == 0, "ACTLR.SMP cannot be set: ACTLR {:#x}, NSACR {:#x}", cpu::read_actlr(), cpu::read_nsacr());
    crate::console::enable_locking();
}

/// Writes a range of memory out to DRAM through every cache level, so that a device reading
/// DRAM sees what the CPU wrote (`DCCMVAC`). The lines stay valid. Works with the MMU or the
/// caches off too.
pub fn clean_dcache_range(start: usize, len: usize) {
    by_line(start, len, |line| {
        // SAFETY: cleaning changes no data in the view of any observer.
        unsafe { asm!("mcr p15, 0, {}, c7, c10, 1", in(reg) line, options(nostack, preserves_flags)) }
    });
}

/// Writes a range out and drops it from the caches (`DCCIMVAC`).
pub fn flush_dcache_range(start: usize, len: usize) {
    by_line(start, len, |line| {
        // SAFETY: clean and invalidate keeps every observer's view of the data.
        unsafe { asm!("mcr p15, 0, {}, c7, c14, 1", in(reg) line, options(nostack, preserves_flags)) }
    });
}

/// After a device wrote a range of DRAM: drops the range from the caches (`DCIMVAC`), so
/// that reads come from DRAM. Discards anything the CPU wrote there and did not clean.
///
/// # Panics
///
/// If `start` or `len` is not a multiple of [`cpu::dcache_line`]: a line shared with other
/// data would lose that data.
pub fn invalidate_dcache_range(start: usize, len: usize) {
    let line = cpu::dcache_line();
    assert!(start.is_multiple_of(line) && len.is_multiple_of(line), "invalidate of {:#x}+{:#x}: not whole lines", start, len);
    by_line(start, len, |line| {
        // SAFETY: the range is whole lines, so only data in the range is discarded, which the
        // caller asks for.
        unsafe { asm!("mcr p15, 0, {}, c7, c6, 1", in(reg) line, options(nostack, preserves_flags)) }
    });
}

fn by_line(start: usize, len: usize, op: impl Fn(usize)) {
    if len == 0 {
        return;
    }
    let step = cpu::dcache_line();
    // SAFETY: a barrier has no effect other than ordering: earlier stores go first.
    unsafe { asm!("dsb", options(nostack, preserves_flags)) };
    let mut line = start & !(step - 1);
    while line < start + len {
        op(line);
        line += step;
    }
    // SAFETY: as above: the operations finish before what follows.
    unsafe { asm!("dsb", options(nostack, preserves_flags)) };
}

/// Writes every dirty line of every data cache level of this core out to DRAM, keeping them,
/// by set and way. The other cores of the cluster must not be writing meanwhile.
pub fn clean_dcache_all() {
    // SAFETY: cleaning keeps every observer's view of the data; the routine uses registers
    // only, which the push and pop keep. Valid with the caches on or off.
    unsafe {
        asm!(
            "push {{r4-r11}}",
            "bl __exynos_dcache_clean_all",
            "pop {{r4-r11}}",
            out("r0") _,
            out("r1") _,
            out("r2") _,
            out("r3") _,
            out("lr") _,
        );
    }
}

/// [`clean_dcache_all`], also dropping the lines.
///
/// Only with the data cache off, or with nothing cacheable written between this and the point
/// where it is turned off: otherwise dirty lines come back at once.
pub fn flush_dcache_all() {
    // SAFETY: as in `clean_dcache_all`; dropping clean lines loses nothing.
    unsafe {
        asm!(
            "push {{r4-r11}}",
            "bl __exynos_dcache_flush_all",
            "pop {{r4-r11}}",
            out("r0") _,
            out("r1") _,
            out("r2") _,
            out("r3") _,
            out("lr") _,
        );
    }
}
