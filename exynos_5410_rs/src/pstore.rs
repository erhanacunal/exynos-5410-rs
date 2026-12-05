//! A few lines kept in DRAM across a restart (Linux's `pstore`, the stock kernel's `sec_log`):
//! what a program that has no other way out (a test run from RAM, its console a UART no one
//! reads) leaves for the next one, which has WiFi, to tell.
//!
//! The record is at [`ADDRESS`], the last MiB of the DRAM the Non-secure world has, which no
//! application of this crate may use for anything else: SBOOT and `uart_boot` leave it as it
//! is across a [`pmu::restart`](crate::drivers::pmu::restart) (DRAM keeps its contents through
//! the chip's software reset). A magic word, the length and a CRC-32 tell a record from what
//! was there.

use crate::{crc32, mmu, soc};

/// Where the record is: its header, then its text.
pub const ADDRESS: usize = soc::DRAM_NS_END - (1 << 20);
/// The most text a record holds.
pub const CAPACITY: usize = (64 << 10) - HEADER;

const HEADER: usize = 12;
const MAGIC: u32 = 0x5053_5452; // "PSTR"

const _: () = assert!(ADDRESS >= soc::DRAM_BASE && ADDRESS + HEADER + CAPACITY <= soc::DRAM_NS_END);

/// Leaves `text` (cut to [`CAPACITY`]) for the next program, written out to DRAM.
pub fn write(text: &[u8]) {
    let text = &text[..text.len().min(CAPACITY)];
    let base = ADDRESS as *mut u32;
    // SAFETY: ADDRESS..ADDRESS + HEADER + CAPACITY is identity-mapped DRAM that no application
    // of this crate uses for anything else (module doc); the copy stays inside it.
    unsafe {
        core::ptr::copy_nonoverlapping(text.as_ptr(), (ADDRESS + HEADER) as *mut u8, text.len());
        base.add(1).write_volatile(text.len() as u32);
        base.add(2).write_volatile(crc32::crc32(text));
        base.write_volatile(MAGIC);
    }
    mmu::clean_dcache_range(ADDRESS, HEADER + text.len());
}

/// The text the previous program left, if a record is there; it is gone after this.
pub fn take() -> Option<&'static [u8]> {
    let text = read();
    clear();
    text
}

/// The text the previous program left, if a record is there; it stays, for the next program
/// too, until [`clear`]: a program that may stop before it has kept it elsewhere reads it so.
pub fn read() -> Option<&'static [u8]> {
    let base = ADDRESS as *const u32;
    // SAFETY: as in `write`: the header's words are in the record's place.
    let (magic, len, crc) = unsafe { (base.read_volatile(), base.add(1).read_volatile(), base.add(2).read_volatile()) };
    if magic != MAGIC || len as usize > CAPACITY {
        return None;
    }
    // SAFETY: inside the record's place; nothing writes it while the text is borrowed but
    // `write`, which no program calls after reading the previous one's record.
    let text = unsafe { core::slice::from_raw_parts((ADDRESS + HEADER) as *const u8, len as usize) };
    (crc32::crc32(text) == crc).then_some(text)
}

/// Forgets the record.
pub fn clear() {
    // SAFETY: the header's first word, in the record's place.
    unsafe { (ADDRESS as *mut u32).write_volatile(0) };
    mmu::clean_dcache_range(ADDRESS, 4);
}
