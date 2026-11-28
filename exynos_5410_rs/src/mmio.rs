//! Volatile access to memory-mapped registers.
//!
//! Crate-private: every caller passes the address of a register of the SoC, from [`soc`]
//! plus an offset from the vendor kernel's headers. These blocks are device memory that
//! stays at its identity address for the whole program, with the MMU off (Strongly-ordered)
//! or on (Device, `mmu`).
//!
//! [`soc`]: crate::soc

use core::ptr;

/// Reads the 32-bit register at `address`.
#[inline]
pub(crate) fn read(address: usize) -> u32 {
    // SAFETY: see the module documentation: `address` is a register of the SoC, aligned, and
    // a read of it has no effect that Rust's memory model can see.
    unsafe { ptr::read_volatile(address as *const u32) }
}

/// Writes the 32-bit register at `address`.
#[inline]
pub(crate) fn write(address: usize, value: u32) {
    // SAFETY: as in `read`; the register is not memory that Rust code holds references to.
    unsafe { ptr::write_volatile(address as *mut u32, value) }
}

/// Reads the 8-bit register at `address`.
#[inline]
pub(crate) fn read8(address: usize) -> u8 {
    // SAFETY: as in `read`.
    unsafe { ptr::read_volatile(address as *const u8) }
}

/// Writes the 8-bit register at `address`.
#[inline]
pub(crate) fn write8(address: usize, value: u8) {
    // SAFETY: as in `write`.
    unsafe { ptr::write_volatile(address as *mut u8, value) }
}

/// Sets the bits of `set` and clears those of `clear` in the register at `address`.
#[inline]
pub(crate) fn modify(address: usize, clear: u32, set: u32) {
    write(address, (read(address) & !clear) | set);
}
