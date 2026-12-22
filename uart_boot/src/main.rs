//! A loader for the BOOT partition: waits for an application image over UART2 or, once it has
//! joined WiFi, over HTTP ([`net`]), checks it and runs it from RAM, so that trying a new build
//! needs no Odin or Heimdall. After the application, a restart (its `r` key, or holding power +
//! volume down) comes back here.
//!
//! Images are `make bin` outputs, `<app>.bin`, sent by `tools/uartboot.py`, or over WiFi by
//! `tools/httpboot.py` (or `curl`). On the UART wire, from the host:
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
//! # At power-on
//!
//! 1. For [`UART_FIRST_MS`], the UART only, with the MMU and caches off.
//! 2. The MMU and caches on. The chip's firmware, its NVRAM and the network to join are read
//!    from USERDATA (`/usr/lib/firmware/wifi/` and `/etc/wifi.txt`: [`storage`], when USERDATA
//!    is ours), each falling back to the
//!    build's copy (`build.rs`, from `firmware/wifi/`). With all three, the chip joins the
//!    network, and [`net`] serves HTTP and the UART together, for good. Its address is printed,
//!    with `send a .bin` again.
//! 3. Without WiFi, or if it does not come up, the UART alone.
//! 4. Then, if nothing has asked for this loader, `init` is looked for on USERDATA as Linux
//!    looks for its first program ([`init`]): the path an `init=` on SBOOT's command line
//!    names, then `/sbin/init`, `/etc/init`, `/bin/init`, `/bin/sh`. The first that is an
//!    image is read and started; the first that is a script (`#!`) has the image its first
//!    line names read and started, and handed the script ([`hand_over`]). This happens
//!    [`net::HTTP_WINDOW_MS`] after the address came, or [`AUTOBOOT_MS`] after step 1 without
//!    WiFi. With none that can be started, this keeps waiting: a broken `init` never locks the
//!    phone out.
//!
//! What asks for this loader, and so holds `init` back this power-on: volume down held at
//! power-on, the key `s`, an image arriving over the UART, or a `POST`, `PUT` or `DELETE` over
//! HTTP (`/boot`, `/system/<NAME>`, `/tree`, `/fs/<PATH>`, `/format`: [`net`], [`storage`]).
//! The key `b` boots `init` at once. `init` is written like any file of USERDATA:
//! `PUT /fs/sbin/init` (`tools/httpboot.py --put app.bin=/sbin/init`), or with a whole tree.
//!
//! # Starting an image
//!
//! The image goes to [`STAGE`], above every application's link address, and runs from there
//! with the MMU and caches off, as SBOOT starts a kernel: its startup moves it down to its link
//! address. The bootloader's `r0`-`r2` are passed on, so the application sees the same ATAGS.
//! With WiFi the MMU and caches are on: [`start`] powers the chip off, writes everything out to
//! DRAM and turns them off first, so the application finds the state the UART path leaves.
//! Only the interpreter of a script gets another list than SBOOT's, at the same address: the
//! command line made longer and the script as its ramdisk ([`init`]).
//!
//! # A charger plugged into a phone that was off
//!
//! SBOOT starts this then too, saying so on the command line: [`charge`] shows a battery
//! filling, the screen going off after some seconds, until the power key is held, which turns
//! the phone on as above. `GET /info` shows SBOOT's command line and the PMIC's power-on cause.
//!
//! Keys while waiting: `r` restart, `d` restart into download mode, `p` power off, `i` print
//! the boot state again, `s` stay here (no autoboot this power-on), `b` boot `init` now.

#![no_std]
#![no_main]

extern crate alloc;

mod archive;
mod charge;
mod crc;
mod init;
mod net;
mod storage;
mod tree;

use core::arch::asm;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use exynos_5410_rs::atags::{Atags, Tag};
use exynos_5410_rs::drivers::bcm4335;
use exynos_5410_rs::drivers::gpio::{Pull, keys};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::{REG_OFFSRC, REG_PWRONSRC, S2mps11};
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::{BootArgs, chipid, console, cpu, mmu, println, soc};

exynos_5410_rs::entry!(main);

/// Where images go: 256 MiB into DRAM, far above the applications at `0x40008000` and below
/// the bootloader's framebuffer ([`soc::BOOTLOADER_FB`]).
const STAGE: usize = 0x5000_0000;
/// The largest image taken.
const MAX_LEN: usize = 64 << 20;
const _: () = assert!(STAGE + MAX_LEN <= soc::BOOTLOADER_FB);
/// Where a packed archive sent to `POST /tree` is opened to, right above the stage it arrived
/// at, and the most it may open to.
const UNPACK: usize = STAGE + MAX_LEN;
const UNPACK_MAX: usize = 256 << 20;
const _: () = assert!(UNPACK + UNPACK_MAX <= soc::BOOTLOADER_FB);
/// Run the image from RAM.
const MAGIC_BOOT: &[u8; 8] = b"EXYNBOOT";
/// Every image starts with a zImage header: `startup.s`, `_start`.
const ZIMAGE_MAGIC_OFFSET: usize = 0x24;
const ZIMAGE_MAGIC: u32 = 0x016f_2818;
const GAP_MS: u64 = 2000;
/// The UART alone at power-on, before WiFi takes some seconds to come up.
const UART_FIRST_MS: u64 = 2000;
/// Without WiFi, the UART alone for this long more before `init` boots.
const AUTOBOOT_MS: u64 = 3000;

/// SBOOT's `r2`: its ATAGS.
static ATAGS: AtomicU32 = AtomicU32::new(0);

/// What `GET /info` answers: SBOOT's command line, whether this is a charger's power-on, and
/// the PMIC's causes of the last power-on and power-off.
pub fn info() -> alloc::string::String {
    use core::fmt::Write;
    let mut text = alloc::string::String::new();
    let args = BootArgs { r0: 0, r1: 0, r2: ATAGS.load(Ordering::Relaxed), load_addr: 0 };
    let cmdline = Atags::new(args.r2).and_then(|tags| tags.cmdline());
    let _ = writeln!(text, "cmdline: {}", cmdline.unwrap_or("<none>"));
    let _ = writeln!(text, "charging power-on: {}", charge::requested(&args));
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let _ = writeln!(text, "PWRONSRC {:x?}, OFFSRC {:x?}", pmic.read(REG_PWRONSRC), pmic.read(REG_OFFSRC));
    text
}

/// Set: `init` is not booted this power-on.
static STAY: AtomicBool = AtomicBool::new(false);

/// Whether `init` stays unbooted this power-on.
pub fn stay() -> bool {
    STAY.load(Ordering::Relaxed)
}

/// No autoboot this power-on (said once).
pub fn hold(why: &str) {
    if !STAY.swap(true, Ordering::Relaxed) {
        println!("uart_boot: {}: staying here, not booting init", why);
    }
}

/// Volume down, pressed now (it reads low).
fn volume_down_held() -> bool {
    keys::VOLUME_DOWN.set_input(Pull::Up);
    Mct::new().delay_ms(1);
    !keys::VOLUME_DOWN.read()
}

/// `init` looked for on USERDATA ([`init::find`]), its image read into [`STAGE`]. `None`, and
/// why printed, without one; then nothing more boots by itself this power-on. Needs the MMU on.
fn load_init() -> Option<init::Init> {
    let begin = Mct::new().micros();
    let cmdline = Atags::new(ATAGS.load(Ordering::Relaxed)).and_then(|tags| tags.cmdline());
    let requested = cmdline.and_then(init::requested);
    let passed = |path: &str, why: &init::Why| println!("uart_boot: {}: {:?}, passed over", path, why);
    match storage::find_init(requested, staged(MAX_LEN), passed) {
        Ok(Some(found)) => {
            let ms = (Mct::new().micros() - begin) / 1000;
            match &found.script {
                Some(script) => println!(
                    "uart_boot: init is the script {} ({} bytes): its interpreter {}, {} bytes, read in {} ms",
                    script.path,
                    script.text.len(),
                    found.path,
                    found.len,
                    ms
                ),
                None => println!("uart_boot: init is {}: {} bytes, read in {} ms", found.path, found.len, ms),
            }
            return Some(found);
        }
        Ok(None) => println!("uart_boot: no init to boot (looked at {:?})", init::PATHS),
        Err(error) => println!("uart_boot: init: {:?}", error),
    }
    STAY.store(true, Ordering::Relaxed);
    println!("uart_boot: send a .bin");
    None
}

/// Where the image's link address is, and so where the room for the ATAGS below it ends.
const ATAGS_END: usize = 0x4000_8000;
/// The longest ATAGS list taken, in words: SBOOT's is some hundred.
const ATAGS_WORDS_MAX: usize = 2048;

/// Writes the ATAGS the interpreter of `script` gets ([`init::parameters`]) over SBOOT's, at
/// the same address, the script after them. `Err` with why, and nothing written, if there is
/// no list of SBOOT's below the image or the new one does not fit there.
fn hand_over(script: &init::Script, args: &BootArgs) -> Result<(), &'static str> {
    let base = args.r2 as usize;
    if !(soc::DRAM_BASE..ATAGS_END).contains(&base) || Atags::new(args.r2).is_none() {
        return Err("no ATAGS below the image to hand it over in");
    }
    let words = ((ATAGS_END - base) / 4).min(ATAGS_WORDS_MAX);
    // SAFETY: base..ATAGS_END is DRAM below this program's link address, where SBOOT left its
    // list (`Atags::new` found its first tag at `base`, aligned) and nothing else is.
    let tags: alloc::vec::Vec<u32> = (0..words).map(|index| unsafe { ((base + index * 4) as *const u32).read_volatile() }).collect();
    let bytes = init::parameters(&tags, args.r2, script);
    if bytes.len() > ATAGS_END - base {
        return Err("no room below the image for the ATAGS and the script");
    }
    // SAFETY: the same range, which the new list and the script fit in; `tags` is a copy, and
    // `info` and `report` read the list anew each time. This program starts at ATAGS_END.
    unsafe { core::ptr::copy_nonoverlapping(bytes.as_ptr(), base as *mut u8, bytes.len()) };
    if let Some(cmdline) = Atags::new(args.r2).and_then(|tags| tags.cmdline()) {
        println!("uart_boot: cmdline for the interpreter: {}", cmdline);
    }
    Ok(())
}

/// Boots `init` from USERDATA. Returns, with why printed and nothing more booting by itself
/// this power-on, if there is none that can be started. Needs the MMU on.
pub fn boot_init(args: &BootArgs) {
    let Some(found) = load_init() else { return };
    if let Some(script) = &found.script
        && let Err(why) = hand_over(script, args)
    {
        println!("uart_boot: {}: {}", script.path, why);
        STAY.store(true, Ordering::Relaxed);
        println!("uart_boot: send a .bin");
        return;
    }
    start(found.len, args);
}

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
        b's' => hold("key s"),
        b'b' if mmu::is_enabled() => boot_init(args),
        b'b' => println!("uart_boot: b: USERDATA is read after the first {} ms", UART_FIRST_MS),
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

/// The UART protocol for `ms`, polled: an image that comes starts.
fn uart_for(mct: Mct, ms: u64, args: &BootArgs) {
    let uart = console::uart();
    let begin = mct.count();
    let mut window = [0u8; 8];
    while mct.count() - begin < ms * COUNTS_PER_MS {
        let Some(byte) = uart.try_read_byte() else { continue };
        window.copy_within(1.., 0);
        window[7] = byte;
        if &window != MAGIC_BOOT {
            key(byte, args);
            continue;
        }
        window = [0; 8];
        hold("an image over the UART");
        match receive(mct) {
            Ok(len) => start(len, args),
            Err(_) => println!("uart_boot: waiting again"),
        }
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
    if !has_zimage_magic() {
        println!("uart_boot: ERROR no zImage magic at {:#x}; send a .bin", ZIMAGE_MAGIC_OFFSET);
        return Err("magic");
    }
    println!("uart_boot: CRC OK");
    Ok(len)
}

/// Whether the image at [`STAGE`] has the zImage magic of `startup.s`.
fn has_zimage_magic() -> bool {
    // SAFETY: inside STAGE..STAGE + MAX_LEN, which only the image being loaded uses.
    let magic = unsafe { ((STAGE + ZIMAGE_MAGIC_OFFSET) as *const u32).read_volatile() };
    magic == ZIMAGE_MAGIC
}

/// The `len` bytes at [`STAGE`]. One user at a time: everything here runs on one core, polled.
fn staged(len: usize) -> &'static mut [u8] {
    // SAFETY: STAGE..STAGE + MAX_LEN is DRAM that only the image being loaded uses (see
    // `receive`), and the length is capped to it.
    unsafe { core::slice::from_raw_parts_mut(STAGE as *mut u8, len.min(MAX_LEN)) }
}

/// The room an archive is opened to. One user at a time, as for [`staged`]. Needs the MMU on
/// to be worth using: it is 256 MiB.
fn unpack_room() -> &'static mut [u8] {
    // SAFETY: UNPACK..UNPACK + UNPACK_MAX is DRAM above the stage and below the bootloader's
    // framebuffer, which nothing else here uses; this program is at 0x40008000.
    unsafe { core::slice::from_raw_parts_mut(UNPACK as *mut u8, UNPACK_MAX) }
}

/// Runs the image at [`STAGE`], `len` bytes, with the bootloader's registers.
fn start(len: usize, args: &BootArgs) -> ! {
    bcm4335::power_off();
    console::flush();
    Mct::new().delay_ms(HANDOVER_MS);
    println!("uart_boot: starting {} bytes at {:#x}", len, STAGE);
    console::flush();
    if mmu::is_enabled() {
        leave_mmu(args);
    }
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

/// [`start`] after WiFi: every data cache level written out to DRAM (the image, and all else
/// this program wrote), then, in one block that touches no memory, the MMU, the caches and
/// branch prediction off, the instruction cache, the predictor and the TLB invalidated, and the
/// jump. What the stack dirties after the clean stays in the disabled caches, never written
/// back: the application's `mmu::enable` invalidates them before it turns them on.
fn leave_mmu(args: &BootArgs) -> ! {
    cpu::disable_irq();
    mmu::clean_dcache_all();
    // SAFETY: identity mapping, so execution carries on at the same addresses with the MMU off.
    // From the SCTLR write on the block uses registers only, and it never returns. STAGE holds
    // a checked image, now in DRAM; the jump is as in `start`.
    unsafe {
        asm!(
            "cpsid aif",
            "dsb",
            "mrc p15, 0, r4, c1, c0, 0",  // SCTLR
            "bic r4, r4, #(1 << 0)",      // M
            "bic r4, r4, #(1 << 2)",      // C
            "bic r4, r4, #(1 << 11)",     // Z
            "bic r4, r4, #(1 << 12)",     // I
            "mcr p15, 0, r4, c1, c0, 0",
            "isb",
            "mov r4, #0",
            "mcr p15, 0, r4, c7, c5, 0",  // ICIALLU
            "mcr p15, 0, r4, c7, c5, 6",  // BPIALL
            "mcr p15, 0, r4, c8, c7, 0",  // TLBIALL
            "dsb",
            "isb",
            "bx r3",
            in("r0") args.r0,
            in("r1") args.r1,
            in("r2") args.r2,
            in("r3") STAGE,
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
    if let Some(cmdline) = Atags::new(args.r2).and_then(|tags| tags.cmdline()) {
        println!("uart_boot: cmdline {}", cmdline);
    }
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
    ATAGS.store(args.r2, Ordering::Relaxed);
    println!();
    report(&args);
    println!("uart_boot: send a .bin (tools/uartboot.py) to {:#x}; keys r d p i s b", STAGE);
    if volume_down_held() {
        hold("volume down held");
    }
    let charging = charge::requested(&args);
    if !charging {
        uart_for(mct, UART_FIRST_MS, &args);
    }
    // The MMU first: the allocator USERDATA's ext4 needs takes a lock with exclusive accesses.
    mmu::enable();
    if charging {
        // Returns when the phone is to be turned on.
        charge::run(mct, &args);
    }
    storage::init();
    if !stay() {
        println!("uart_boot: then init from USERDATA, unless asked to stay (s, volume down, an image)");
    }
    if let Some(settings) = net::settings() {
        println!("uart_boot: joining WiFi (UART still served after it)");
        console::flush();
        net::run(&settings, &args);
    } else if !stay() {
        uart_for(mct, AUTOBOOT_MS, &args);
    }
    if !stay() {
        boot_init(&args);
    }
    println!("uart_boot: send a .bin (UART)");
    loop {
        wait_magic(&args);
        hold("an image over the UART");
        match receive(mct) {
            Ok(len) => start(len, &args),
            Err(_) => {
                println!("uart_boot: waiting again");
                console::flush();
            }
        }
    }
}
