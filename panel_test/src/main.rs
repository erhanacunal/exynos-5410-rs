//! Brings the DSI master and the panel up again with this crate's code, leaving the PMIC's
//! supplies and FIMD's setup as the bootloader left them.
//!
//! 1. Draws colour bars into the bootloader's framebuffer, as `display_test` does.
//! 2. Prints the DSIM registers the bring-up will program next to the bootloader's.
//! 3. Stops FIMD, turns the panel off over the existing link, then [`Dsim::init`] from a
//!    software reset, with the panel's reset pulse in the middle, and the panel's power-on
//!    commands. FIMD starts again.
//! 4. Measures the refresh rate and moves a square, to show the picture comes back through
//!    the new link.
//!
//! Keys afterwards: `u` bring-up again, `b` panel off, `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::dsim::{self, Dsim};
use exynos_5410_rs::drivers::fimd::{self, Framebuffer, Window};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s6e8fa0;
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

const BARS: [u32; 8] = [0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF00, 0xFF00FF, 0xFF0000, 0x0000FF, 0x000000];
const VSYNC_POLLS: u32 = 5_000_000;

fn bars(fb: &Framebuffer) {
    let width = fb.width / BARS.len() as u32;
    for (i, &color) in BARS.iter().enumerate() {
        let x = i as u32 * width;
        let w = if i == BARS.len() - 1 { fb.width - x } else { width };
        fb.fill_rect(x, 0, w, fb.height, color);
    }
    fb.flush();
}

fn dump(title: &str) {
    println!("{}", title);
    for (name, offset) in dsim::REGISTERS {
        if dsim::is_plain(offset) {
            println!("  {:10} {:#010x}", name, dsim::read(offset));
        }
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

fn bring_up(mct: &Mct) {
    let dsim = Dsim::new();
    println!("panel off over the current link: {:?}", s6e8fa0::power_off(&dsim));
    fimd::stop();
    println!("FIMD stopped, VIDCON0 {:#010x}", fimd::vidcon0());

    let begin = mct.micros();
    let result = dsim.init(&dsim::GT_I9500_TIMING, s6e8fa0::reset);
    println!("Dsim::init: {:?} in {} us", result, mct.micros() - begin);
    if result.is_err() {
        dump("DSIM after the failed init:");
        return;
    }
    mct.delay_ms(18);
    let begin = mct.micros();
    let result = s6e8fa0::power_on(&dsim);
    println!("panel power on: {:?} in {} ms", result, (mct.micros() - begin) / 1000);
    fimd::start();
    println!("FIMD started, VIDCON0 {:#010x}", fimd::vidcon0());
    dump("DSIM after our bring-up:");
    refresh(mct);
}

fn square(fb: &Framebuffer) {
    let size = 200;
    let x = (fb.width - size) / 2;
    let mut y = 0;
    while y + size + 8 < fb.height {
        fimd::wait_vsync(VSYNC_POLLS);
        fb.fill_rect(x, y, size, 8, 0x404040);
        fb.fill_rect(x, y + 8, size, size, 0xFF8000);
        fb.flush_rows(y, size + 8);
        y += 8;
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== panel_test ===");
    let Some(fb) = Window::all().find_map(|w| w.framebuffer()) else {
        println!("no window with a 32-bit buffer");
        done(&mct, None)
    };
    mmu::enable();
    bars(&fb);

    dump("DSIM as the bootloader left it:");
    println!("planned:");
    for (name, value) in dsim::planned_registers(&dsim::GT_I9500_TIMING) {
        println!("  {:10} {:#010x}", name, value);
    }

    println!("bring-up in 3 s: the screen should go dark, then show the bars again");
    mct.delay_ms(3000);
    bring_up(&mct);
    square(&fb);
    done(&mct, Some(fb))
}

fn done(mct: &Mct, fb: Option<Framebuffer>) -> ! {
    println!("panel_test done. Keys: u bring-up again, b panel off, r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'u' => {
                bring_up(mct);
                if let Some(fb) = fb {
                    bars(&fb);
                    square(&fb);
                }
            }
            b'b' => {
                println!("panel off: {:?}", s6e8fa0::power_off(&Dsim::new()));
                fimd::stop();
            }
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
