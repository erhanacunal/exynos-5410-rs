//! Brings the DSI master and the panel up again with this crate's code, leaving the PMIC's
//! supplies and FIMD's setup as the bootloader left them.
//!
//! Draws colour bars into the bootloader's framebuffer, prints the DSIM registers the bring-up
//! programs next to the bootloader's, and whether video frames pass the DSI master. Then, one
//! per key, from SBOOT's display each time (restart in between):
//!
//! - `1`: the panel only (reset pulse, power-on commands), the DSI master as SBOOT left it;
//! - `2`: the DSI master only ([`Dsim::init`] from a software reset, the path FIFO reset), the
//!   panel left on;
//! - `3`: both.
//!
//! Each reports frame activity before and after, the refresh rate, and redraws the bars and a
//! moving square. A dark screen after `1` points at the panel's setup (brightness and gamma
//! are not sent yet); after `2`, at the link.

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

fn activity(label: &str) {
    let (frame_done, idle) = Dsim::new().link_activity(50_000, 10_000);
    println!(
        "{}: FRAME_DONE {}, data lanes idle in {} of 10000 reads, STATUS {:#010x}, DISP1BLK_CFG {:#010x}",
        label, frame_done, idle, dsim::read(0), fimd::path().0
    );
}

/// What a step redoes.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    /// Panel reset and power-on commands only; the DSI master as it is.
    PanelOnly,
    /// The DSI master only, with the path FIFO reset; the panel left on as it is.
    LinkOnly,
    /// Both, with the path FIFO reset.
    Full,
}

fn run(mct: &Mct, step: Step) {
    let dsim = Dsim::new();
    activity("before");
    if step != Step::LinkOnly {
        println!("panel off: {:?}", s6e8fa0::power_off(&dsim));
    }
    fimd::stop();
    if step == Step::PanelOnly {
        s6e8fa0::reset();
        println!("panel reset");
    } else {
        let begin = mct.micros();
        let result = if step == Step::Full { dsim.init(&dsim::GT_I9500_TIMING, s6e8fa0::reset) } else { dsim.init(&dsim::GT_I9500_TIMING, || {}) };
        println!("Dsim::init: {:?} in {} us", result, mct.micros() - begin);
        if result.is_err() {
            dump("DSIM after the failed init:");
            return;
        }
        fimd::reset_path_fifo();
        mct.delay_ms(18);
    }
    if step != Step::LinkOnly {
        println!("panel power on: {:?}", s6e8fa0::power_on(&dsim));
    }
    fimd::start();
    mct.delay_ms(100);
    activity("after");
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

    activity("as the bootloader left it");
    done(&mct, Some(fb))
}

fn done(mct: &Mct, fb: Option<Framebuffer>) -> ! {
    println!("Keys (restart with r between them, each starts from SBOOT's display):");
    println!("  1 panel only: panel reset + power-on commands, DSI master untouched");
    println!("  2 link only: DSI master from reset + path FIFO reset, panel untouched");
    println!("  3 both");
    println!("  b panel off, r restart, d download mode");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            key @ (b'1' | b'2' | b'3') => {
                let step = match key {
                    b'1' => Step::PanelOnly,
                    b'2' => Step::LinkOnly,
                    _ => Step::Full,
                };
                run(mct, step);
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
