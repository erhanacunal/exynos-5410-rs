//! A loader for the BOOT partition: waits for an application image over UART2, checks it and
//! runs it from RAM, so that trying a new build needs no Odin or Heimdall. After the
//! application, a restart (its `r` key, or holding power + volume down) comes back here.
//!
//! Images are `make bin` outputs, `<app>.bin`, sent by `tools/uartboot.py`. On the wire, from
//! the host:
//!
//! | Bytes | Content |
//! |---|---|
//! | 8 | `EXYNBOOT` |
//! | 4 | length, little-endian |
//! | 4 | CRC-32 (IEEE, as zlib's) of the image, little-endian |
//! | length | the image |
//!
//! and back, a line each: `uart_boot: receiving <length> bytes`, then `uart_boot: CRC OK` or
//! `uart_boot: ERROR ...`. A gap of [`GAP_MS`] in the image gives it up, and this waits again.
//!
//! # Starting an image
//!
//! The image goes to [`STAGE`], above every application's link address, and runs from there
//! with the MMU and caches off, as SBOOT starts a kernel: its startup moves it down to its link
//! address. The bootloader's `r0`-`r2` are passed on, so the application sees the same ATAGS.
//! This program never turns the MMU or the caches on, so there is nothing to leave first.
//!
//! Keys while waiting: `r` restart, `d` restart into download mode, `p` power off, `i` print
//! the boot state again.

#![no_std]
#![no_main]

mod crc;

use core::arch::asm;

use exynos_5410_rs::atags::{Atags, Tag};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::{BootArgs, chipid, console, cpu, println, soc};

exynos_5410_rs::entry!(main);

/// Where images go: 256 MiB into DRAM, far above the applications at `0x40008000` and below
/// the bootloader's framebuffer ([`soc::BOOTLOADER_FB`]).
const STAGE: usize = 0x5000_0000;
/// The largest image taken.
const MAX_LEN: usize = 64 << 20;
const _: () = assert!(STAGE + MAX_LEN <= soc::BOOTLOADER_FB);
/// Run the image from RAM.
const MAGIC_BOOT: &[u8; 8] = b"EXYNBOOT";
/// Every image starts with a zImage header: `startup.s`, `_start`.
const ZIMAGE_MAGIC_OFFSET: usize = 0x24;
const ZIMAGE_MAGIC: u32 = 0x016f_2818;
const GAP_MS: u64 = 2000;
/// Time for the host's sender to exit and a terminal to take the port back before the
/// application speaks.
const HANDOVER_MS: u64 = 300;
const COUNTS_PER_MS: u64 = soc::MCT_CLOCK_HZ as u64 / 1000;

fn byte_within_gap(mct: Mct) -> Option<u8> {
    let uart = console::uart();
    let begin = mct.count();
    loop {
        if let Some(byte) = uart.try_read_byte() {
            return Some(byte);
        }
        if mct.count() - begin > GAP_MS * COUNTS_PER_MS {
            return None;
        }
    }
}

fn word(mct: Mct) -> Option<u32> {
    let mut bytes = [0; 4];
    for byte in &mut bytes {
        *byte = byte_within_gap(mct)?;
    }
    Some(u32::from_le_bytes(bytes))
}

/// Acts on a key typed while waiting. The magic holds none of these.
fn key(byte: u8, args: &BootArgs) {
    match byte {
        b'r' => pmu::restart(BootMode::Normal),
        b'd' => pmu::restart(BootMode::Download),
        b'p' => pmu::power_off(),
        b'i' => report(args),
        _ => {}
    }
}

/// Waits for the magic, acting on keys meanwhile.
fn wait_magic(args: &BootArgs) {
    let uart = console::uart();
    // The last 8 bytes received, oldest first.
    let mut window = [0u8; 8];
    loop {
        let byte = uart.read_byte();
        window.copy_within(1.., 0);
        window[7] = byte;
        if &window == MAGIC_BOOT {
            return;
        }
        key(byte, args);
    }
}

/// One image after its magic: its length, if it arrived whole and right.
fn receive(mct: Mct) -> Result<usize, &'static str> {
    let len = word(mct).ok_or("no length")? as usize;
    let want = word(mct).ok_or("no CRC")?;
    if !(ZIMAGE_MAGIC_OFFSET + 4..=MAX_LEN).contains(&len) {
        println!("uart_boot: ERROR length {} out of range", len);
        return Err("length");
    }
    println!("uart_boot: receiving {} bytes", len);
    console::flush();
    let mut crc = crc::START;
    for offset in 0..len {
        let Some(byte) = byte_within_gap(mct) else {
            println!("uart_boot: ERROR timeout after {} of {} bytes", offset, len);
            return Err("timeout");
        };
        // SAFETY: STAGE..STAGE + MAX_LEN is DRAM that nothing here uses: this program is at
        // 0x40008000, the ATAGS below it, the bootloader's framebuffer above STAGE + MAX_LEN.
        unsafe { ((STAGE + offset) as *mut u8).write_volatile(byte) };
        crc = crc::update(crc, &[byte]);
    }
    let got = crc::finish(crc);
    if got != want {
        println!("uart_boot: ERROR CRC {:#010x}, sent {:#010x}", got, want);
        return Err("CRC");
    }
    // SAFETY: inside the image just placed at STAGE, which is longer than this word's end.
    let magic = unsafe { ((STAGE + ZIMAGE_MAGIC_OFFSET) as *const u32).read_volatile() };
    if magic != ZIMAGE_MAGIC {
        println!("uart_boot: ERROR no zImage magic at {:#x}: {:#010x}; send a .bin", ZIMAGE_MAGIC_OFFSET, magic);
        return Err("magic");
    }
    println!("uart_boot: CRC OK");
    Ok(len)
}

/// Runs the image at [`STAGE`], `len` bytes, with the bootloader's registers.
fn start(mct: Mct, len: usize, args: &BootArgs) -> ! {
    console::flush();
    mct.delay_ms(HANDOVER_MS);
    println!("uart_boot: starting {} bytes at {:#x}", len, STAGE);
    console::flush();
    // SAFETY: the MMU and caches have stayed off since startup, so the image is in DRAM as
    // written; the barriers order it before the jump, and the instruction cache and branch
    // predictor hold nothing of it. STAGE holds a checked image whose first instruction is ARM
    // code, and its startup expects exactly this state: that of a kernel started by SBOOT.
    unsafe {
        asm!(
            "cpsid aif",
            "dsb",
            "mcr p15, 0, {zero}, c7, c5, 0", // ICIALLU
            "mcr p15, 0, {zero}, c7, c5, 6", // BPIALL
            "dsb",
            "isb",
            "bx {entry}",
            zero = in(reg) 0,
            entry = in(reg) STAGE,
            in("r0") args.r0,
            in("r1") args.r1,
            in("r2") args.r2,
            options(noreturn),
        )
    }
}

/// What SBOOT left: printed at power-on and on the key `i`.
fn report(args: &BootArgs) {
    let cpsr = cpu::entry_cpsr();
    println!(
        "uart_boot: {} rev {:#04x}, cluster {} core {} {:?}, entered in {:?} mode at {:#010x}",
        if chipid::is_exynos5410() { "Exynos 5410" } else { "unknown chip" },
        chipid::revision(),
        cpu::cluster(),
        cpu::id(),
        cpu::core_type(),
        cpu::Mode::from_psr(cpsr),
        args.load_addr,
    );
    println!("uart_boot: r0 {:#x} r1 {:#x} r2 {:#x}", args.r0, args.r1, args.r2);
    if let Some(tags) = Atags::new(args.r2) {
        for tag in tags {
            if let Tag::Mem { start, size } = tag {
                println!("uart_boot: DRAM {:#010x}..{:#010x}", start, start as u64 + size as u64);
            }
        }
    }
}

fn main(args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    // Whatever the bootloader left unmasked: this program polls.
    console::uart().mask_interrupts();
    println!();
    report(&args);
    println!("uart_boot: send a .bin (tools/uartboot.py) to {:#x}; keys r d p i", STAGE);
    loop {
        wait_magic(&args);
        match receive(mct) {
            Ok(len) => start(mct, len, &args),
            Err(_) => {
                println!("uart_boot: waiting again");
                console::flush();
            }
        }
    }
}
