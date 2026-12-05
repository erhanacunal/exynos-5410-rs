//! Bare-metal runtime for the Samsung Exynos 5410 (4 × Cortex-A15 + 4 × Cortex-A7), as found in
//! the Galaxy S4 GT-I9500, started from the phone's own bootloader.
//!
//! The image starts with a Linux zImage header, so the bootloader (Samsung SBOOT) boots it from
//! the BOOT partition as it boots a kernel. It moves itself to its link address when started
//! elsewhere, above or below it.
//!
//! An application depends on this crate, provides a `memory.x` and writes a `main`:
//!
//! ```ignore
//! #![no_std]
//! #![no_main]
//!
//! use exynos_5410_rs::{BootArgs, println};
//!
//! exynos_5410_rs::entry!(main);
//!
//! fn main(args: BootArgs) -> ! {
//!     println!("r2 = {:#x}", args.r2);
//!     exynos_5410_rs::cpu::halt()
//! }
//! ```
//!
//! # Environment `main` runs in
//!
//! Core 0 of the cluster the bootloader started (the others are held by the secure firmware),
//! Non-secure SVC mode, IRQ, FIQ and asynchronous aborts masked, MMU and caches off, `.bss`
//! zeroed, VFP and NEON enabled. With the MMU off every data access is Strongly-ordered, hence
//! uncached and slow, and an unaligned access raises a data abort (`SCTLR.A` is set).
//! [`mmu::enable`] turns on the MMU and the caches (L1 and the cluster's L2), and
//! [`smp::start_cpu`] starts the other cores of the cluster.
//!
//! The console is UART2 as the bootloader left it (115200 8N1), which reaches the micro-USB
//! port through the phone's USB switch when a UART jig (619 kΩ on the ID pin) is plugged in.
//!
//! All references to "the vendor kernel" are to `android_kernel_samsung_exynos5410`
//! (Linux 3.4, LineageOS, `lineageos_ja3gxx_defconfig`), the GT-I9500's kernel source.

#![no_std]
#![deny(unsafe_op_in_unsafe_fn)]
#![deny(clippy::undocumented_unsafe_blocks)]
#![warn(missing_docs)]

#[cfg(feature = "heap")]
extern crate alloc;

pub mod asv;
pub mod atags;
pub mod chipid;
pub mod clock;
pub mod console;
pub mod cpu;
pub mod cpufreq;
pub mod crypto;
pub mod crc32;
pub mod drivers;
#[cfg(feature = "embassy")]
pub mod embassy;
pub mod exceptions;
pub mod g3dfreq;
pub mod gpt;
#[cfg(feature = "heap")]
pub mod heap;
pub mod input;
pub mod irq;
pub mod kfc;
pub mod kfcfreq;
pub mod load;
pub mod mmu;
pub mod nvram;
#[cfg(feature = "panic-handler")]
mod panic;
pub mod pstore;
pub mod smc;
pub mod smp;
pub mod standby;
pub mod suspend;
pub mod switcher;
pub mod wifi;
pub mod wpa;
pub mod soc;
pub mod thermal;
pub mod time;
#[cfg(feature = "user")]
pub mod user;

mod mmio;

/// State of the CPU when the bootloader jumped to `_start`.
///
/// Started as a Linux kernel: `r0` = 0, `r1` = machine type, `r2` = address of the ATAGS
/// ([`atags`]). Measured from SBOOT: 0, [`soc::MACHINE_TYPE`], 0x40000100, with the image at
/// 0x40008000 in SVC mode. From `uart_boot`, the same three registers as `uart_boot` itself
/// was given.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootArgs {
    /// Value of `r0`.
    pub r0: u32,
    /// Value of `r1`: the machine type.
    pub r1: u32,
    /// Value of `r2`: the ATAGS (or a device tree) address.
    pub r2: u32,
    /// Address the image was started from, before any self-relocation. `main` always runs at
    /// the link address.
    pub load_addr: u32,
}

/// Declares the application's entry point.
///
/// The function must have the signature `fn(BootArgs) -> !`; anything else fails to compile.
/// Omitting `entry!` fails to link, on the symbol `__exynos_main`.
#[macro_export]
macro_rules! entry {
    ($main:path) => {
        const _: () = {
            #[unsafe(no_mangle)]
            extern "C" fn __exynos_main(r0: u32, r1: u32, r2: u32, load_addr: u32) -> ! {
                let main: fn($crate::BootArgs) -> ! = $main;
                main($crate::BootArgs { r0, r1, r2, load_addr })
            }
        };
    };
}
