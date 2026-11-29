//! Sets FIMD1 up again with this crate's code ([`fimd::init`]), scanning out a buffer of our
//! own at [`FB_BASE`] instead of the bootloader's, and then the whole display path from reset.
//!
//! At start: the FIMD registers and display clocks as SBOOT left them next to the values
//! `fimd::init` writes (`*` where they differ), and IELCD's registers. Then, one per key, from
//! SBOOT's display each time (restart in between):
//!
//! - `f`: FIMD only, through mDNIe and IELCD as SBOOT left them;
//! - `g`: FIMD only, straight to the DSI master (mDNIe bypassed);
//! - `a`: everything from reset: panel off, [`Dsim::init`] with the panel reset, the panel's
//!   power-on commands, `fimd::init` through mDNIe;
//! - `z`: as `a`, with mDNIe bypassed;
//! - `x`: [`display::init`], the same as `z` in one call, at the kernel's default brightness.
//!
//! Measured: `f`, `g`, `a`, `z` and `x` all show the new buffer at 60 frames per second; the
//! brightness keys dim the panel down to 10 nit and back; `o`, `p` and `c` turn the supplies
//! off and on, and the display comes back each time.
//!
//! Supplies (the PMIC's LDO25 and LDO28): `o` turns the display off with them, `p` on again
//! with [`display::power_on`], `c` does both with 0.5 s off. The PMIC keeps them off through a
//! restart: `p` (or holding the power key until the phone restarts) brings them back.
//!
//! Brightness: `+` and `-` step through the panel's 54 levels (10 to 300 nit), `l` goes to the
//! kernel's default (143 nit), all computed from the panel's calibration, read at start.
//!
//! Each draws colour bars into the new buffer first, so the picture shows the new buffer when it
//! comes up (SBOOT's buffer still holds its logo), then reports the panel's power mode, the
//! frame rate, and moves a square down the screen.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::dsim::{self, Dsim};
use exynos_5410_rs::drivers::fimd::{self, Framebuffer, Path, Window};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::{self, S2mps11};
use exynos_5410_rs::drivers::s6e8fa0::{self, Brightness, aid};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// Our buffer: free DRAM above SBOOT's (0x67000000, 8 MiB).
const FB_BASE: usize = 0x6800_0000;
/// The window SBOOT and the vendor kernel use (`default_win = 2`).
const WINDOW: Window = Window::new(2);
const FB: Framebuffer = Framebuffer::new(FB_BASE, 1080, 1920);

// Not the order the display test used, so it is plain which buffer is on the screen.
const BARS: [u32; 8] = [0x0000FF, 0xFF0000, 0xFF00FF, 0x00FF00, 0x00FFFF, 0xFFFF00, 0xFFFFFF, 0x000000];
const VSYNC_POLLS: u32 = 5_000_000;

fn bars(fb: &Framebuffer) {
    let height = fb.height / BARS.len() as u32;
    for (i, &color) in BARS.iter().enumerate() {
        let y = i as u32 * height;
        let h = if i == BARS.len() - 1 { fb.height - y } else { height };
        fb.fill_rect(0, y, fb.width, h, color);
    }
    fb.flush();
}

fn square(fb: &Framebuffer) {
    let size = 200;
    let y = (fb.height - size) / 2;
    let mut x = 0;
    while x + size + 8 < fb.width {
        fimd::wait_vsync(VSYNC_POLLS);
        fb.fill_rect(x, y, 8, size, 0x404040);
        fb.fill_rect(x + 8, y, size, size, 0xFF8000);
        fb.flush_rows(y, size);
        x += 8;
    }
}

fn refresh(mct: &Mct) {
    if !fimd::wait_vsync(VSYNC_POLLS) {
        println!("refresh: no vertical sync");
        return;
    }
    let begin = mct.micros();
    let mut frames = 0u64;
    while mct.micros() - begin < 1_000_000 {
        if !fimd::wait_vsync(VSYNC_POLLS) {
            println!("refresh: vertical sync stopped");
            return;
        }
        frames += 1;
    }
    println!("refresh {} frames in 1 s", frames);
}

fn mode(label: &str) {
    match s6e8fa0::power_mode(&Dsim::new()) {
        Ok(m) => println!("{}: power mode {:#04x}", label, m),
        Err(error) => println!("{}: power mode read failed: {:?}", label, error),
    }
}

fn supplies(label: &str) {
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    for number in [s2mps11::LDO_LCD_1V8, s2mps11::LDO_LCD_2V8] {
        match pmic.ldo(number) {
            Ok(ldo) => println!("{}: LDO{} {:#04x} {:?} {} mV", label, number, ldo.raw, ldo.mode, ldo.millivolts),
            Err(error) => println!("{}: LDO{} read failed: {:?}", label, number, error),
        }
    }
}

fn report(title: &str, path: Path) {
    println!("{} (planned for {:?}, * differs):", title, path);
    for (name, address, planned) in fimd::planned_registers(&fimd::GT_I9500_TIMING, WINDOW, &FB, path) {
        let now = fimd::planned_register(address);
        let mark = if now == planned { ' ' } else { '*' };
        println!("  {:14} {:#010x}  planned {:#010x} {}", name, now, planned, mark);
    }
    let [src, mask, div, gate] = fimd::clocks();
    println!("  clocks: CLKSRC {:#010x} MASK {:#010x} DIV {:#010x} GATE {:#010x}", src, mask, div, gate);
    println!("  DISP1BLK_CFG {:#010x}", fimd::path().0);
}

fn run(mct: &Mct, path: Path, everything: bool) {
    bars(&FB);
    let dsim = Dsim::new();
    if everything {
        println!("panel off: {:?}", s6e8fa0::power_off(&dsim));
        fimd::stop();
        let result = dsim.init(&dsim::GT_I9500_TIMING, s6e8fa0::reset);
        println!("Dsim::init: {:?}", result);
        if result.is_err() {
            return;
        }
        fimd::reset_path_fifo();
        mct.delay_ms(18);
        println!("panel power on: {:?}", s6e8fa0::power_on(&dsim, None));
    }
    let begin = mct.micros();
    fimd::init(&fimd::GT_I9500_TIMING, WINDOW, &FB, path);
    println!("fimd::init({:?}) in {} us", path, mct.micros() - begin);
    mct.delay_ms(100);
    mode("after");
    refresh(mct);
    report("FIMD now", path);
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== fimd_test ===");
    mmu::enable();
    report("FIMD as the bootloader left it", Path::Mdnie);
    println!("IELCD:");
    for (name, offset) in fimd::IELCD_REGISTERS {
        println!("  {:10} {:#010x}", name, fimd::ielcd_register(offset));
    }
    mode("as the bootloader left it");
    supplies("as the bootloader left it");
    let calibration = match s6e8fa0::read_calibration(&Dsim::new()) {
        Ok(c) => {
            println!("calibration: MTP offsets VT..V255 {:?}", c.offsets());
            println!("calibration: B6 {:02x?} (ELVSS base: the second)", c.elvss());
            Some(c)
        }
        Err(error) => {
            println!("reading the calibration failed: {:?}; no brightness keys", error);
            None
        }
    };
    // SBOOT's: the 300-nit reference.
    let mut level = aid::LEVEL_COUNT - 1;

    println!("Keys (restart with r between them, each starts from SBOOT's display):");
    println!("  f FIMD from scratch with our buffer, through mDNIe as SBOOT left it");
    println!("  g FIMD from scratch with our buffer, straight to DSIM (mDNIe bypassed)");
    println!("  a everything from reset: DSIM, panel reset and power-on, FIMD (through mDNIe)");
    println!("  z as a, mDNIe bypassed");
    println!("  x display::init (as z, in one call), 143 nit");
    println!("  o display off with its supplies (LDO25, LDO28), p on again, c off 0.5 s and on");
    println!("  + / - brightness one level up / down, l the kernel's default (143 nit)");
    println!("  m panel power mode, r restart, d download mode");
    let uart = console::uart();
    loop {
        let (path, everything) = match uart.read_byte() {
            b'f' => (Path::Mdnie, false),
            b'g' => (Path::Direct, false),
            b'a' => (Path::Mdnie, true),
            b'z' => (Path::Direct, true),
            b'm' => {
                mode("now");
                continue;
            }
            b'x' => {
                bars(&FB);
                level = aid::level_for_brightness(143);
                let begin = mct.micros();
                let result = display::init(&FB, calibration.as_ref(), level);
                println!("display::init: {:?} in {} us", result, mct.micros() - begin);
                mct.delay_ms(100);
                mode("after");
                refresh(&mct);
                square(&FB);
                continue;
            }
            key @ (b'o' | b'p' | b'c') => {
                if key != b'p' {
                    println!("display::power_off: {:?}", display::power_off());
                    supplies("off");
                    mode("off");
                    if key == b'o' {
                        continue;
                    }
                    mct.delay_ms(500);
                }
                bars(&FB);
                level = aid::level_for_brightness(143);
                let begin = mct.micros();
                let result = display::power_on(&FB, calibration.as_ref(), level);
                println!("display::power_on: {:?} in {} us", result, mct.micros() - begin);
                supplies("on");
                mct.delay_ms(100);
                mode("after");
                refresh(&mct);
                square(&FB);
                continue;
            }
            key @ (b'+' | b'-' | b'l') => {
                let Some(calibration) = calibration else { continue };
                level = match key {
                    b'+' => (level + 1).min(aid::LEVEL_COUNT - 1),
                    b'-' => level.saturating_sub(1),
                    _ => aid::level_for_brightness(143),
                };
                let brightness = Brightness::level(&calibration, level);
                let result = brightness.write(&Dsim::new());
                println!(
                    "level {} ({} nit): {:?}  gamma {:02x?} AOR {:02x?} ELVSS {:02x?}",
                    level,
                    aid::nit(level),
                    result,
                    &brightness.gamma[1..7],
                    &brightness.aor[6..],
                    brightness.elvss[2]
                );
                continue;
            }
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => continue,
        };
        run(&mct, path, everything);
        square(&FB);
    }
}
