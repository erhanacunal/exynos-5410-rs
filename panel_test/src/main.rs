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
//! - `3`: both, without brightness registers;
//! - `4`: both, writing back the gamma, AOR and ELVSS read from the panel before the reset;
//! - `5`: both, with the kernel's reference gamma;
//! - `6`, `7`: the panel off and on again without a reset, with the full or the minimal
//!   (sleep out, display on) commands; `8`: a reset and the minimal commands.
//!
//! `9`: as 8 with the HS clock off during the reset; `0`: as 9 with the commands in LP mode.
//!
//! Measured: a panel reset with the continuous HS clock on the clock lane (8) leaves the panel
//! dark: it reads back fine until sleep out, then answers every read with SoT errors. With the
//! clock lane in LP-11 during the reset (9) the picture comes back; LP commands (0) are not
//! needed. Since [`Dsim::init`] and step 1 turn the HS clock off around the reset, every key
//! shows the picture (1, 3 and 5 checked: 60 frames per second). The panel's DCS power mode (0x0A) is printed around each step.
//!
//! Each reports frame activity before and after, the refresh rate, and redraws the bars and a
//! moving square.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::dsim::{self, Dsim};
use exynos_5410_rs::drivers::fimd::{self, Framebuffer, Window};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s6e8fa0::{self, Brightness};
use exynos_5410_rs::{BootArgs, console, mmu, print, println};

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

/// Reads the panel's ID, MTP and brightness registers over the bootloader's link.
fn read_panel() {
    let dsim = Dsim::new();
    let mut id = [0u8; 3];
    println!("panel ID: {:?} {:02x?}", dsim.dcs_read(s6e8fa0::REG_ID, &mut id), id);
    let mut mtp = [0u8; 39];
    println!("MTP: {:?} {:02x?}", dsim.dcs_read(s6e8fa0::REG_MTP, &mut mtp), mtp);
    match Brightness::read(&dsim) {
        Ok(b) => println!("brightness now: gamma {:02x?} AOR {:02x?} ELVSS {:02x?}", b.gamma, b.aor, b.elvss),
        Err(error) => println!("brightness registers: {:?}", error),
    }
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
    /// Both, writing back the brightness registers read before the reset.
    FullReadBack,
    /// Both, with the kernel's reference gamma.
    FullDefault,
    /// Panel off and on again with the full power-on commands; no reset, link untouched.
    OffOn,
    /// Panel off, then only sleep out and display on; no reset, link untouched.
    OffMinimal,
    /// Panel reset, then only sleep out and display on; link untouched.
    ResetMinimal,
    /// HS clock off (clock lane to LP-11) during the reset, back on, minimal commands.
    ResetClockOff,
    /// As `ResetClockOff`, with the commands after the reset sent in low-power mode.
    ResetClockOffLp,
}

fn mode(label: &str) {
    match s6e8fa0::power_mode(&Dsim::new()) {
        Ok(m) => println!(
            "{}: power mode {:#04x} (booster {}, sleep out {}, normal {}, display on {})",
            label, m, m >> 7 & 1, m >> 4 & 1, m >> 3 & 1, m >> 2 & 1
        ),
        Err(error) => {
            print!("{}: power mode read failed: {:?}", label, error);
            if let dsim::Error::ReadError(word) = error {
                for name in Dsim::error_names(word) {
                    print!(" [{}]", name);
                }
            }
            println!();
        }
    }
}

/// Steps 6-8: the panel alone, the link as it is.
fn run_panel(mct: &Mct, step: Step) {
    let dsim = Dsim::new();
    mode("before");
    if step != Step::ResetMinimal {
        println!("panel off: {:?}", s6e8fa0::power_off(&dsim));
        mode("after off");
    }
    fimd::stop();
    let clock_off = matches!(step, Step::ResetClockOff | Step::ResetClockOffLp);
    if clock_off {
        dsim.set_hs_clock(false);
        println!("HS clock off, STATUS {:#010x}", dsim::read(0));
    }
    if matches!(step, Step::ResetMinimal | Step::ResetClockOff | Step::ResetClockOffLp) {
        s6e8fa0::reset();
        println!("panel reset");
    }
    if step == Step::ResetClockOffLp {
        dsim.set_command_lp(true);
        println!("commands in LP mode");
    }
    if clock_off {
        dsim.set_hs_clock(true);
        println!("HS clock on, STATUS {:#010x}", dsim::read(0));
    }
    if step != Step::OffOn && step != Step::OffMinimal {
        mode("after reset");
    }
    let result = if step == Step::OffOn { s6e8fa0::power_on(&dsim, None) } else { s6e8fa0::minimal_on(&dsim) };
    println!("panel on: {:?}", result);
    mode("after on, FIMD stopped");
    if step == Step::ResetClockOffLp {
        dsim.set_command_lp(false);
        println!("commands in HS again");
        mode("after on, HS");
    }
    fimd::start();
    mct.delay_ms(100);
    mode("after on, FIMD running");
}

fn run(mct: &Mct, step: Step) {
    if matches!(step, Step::OffOn | Step::OffMinimal | Step::ResetMinimal | Step::ResetClockOff | Step::ResetClockOffLp) {
        run_panel(mct, step);
        return;
    }
    let dsim = Dsim::new();
    activity("before");
    mode("before");
    let brightness = match step {
        Step::FullReadBack => match Brightness::read(&dsim) {
            Ok(b) => {
                println!("read back: gamma {:02x?}", b.gamma);
                println!("           AOR {:02x?} ELVSS {:02x?}", b.aor, b.elvss);
                Some(b)
            }
            Err(error) => {
                println!("reading the brightness registers failed: {:?}; using the default", error);
                Some(Brightness::DEFAULT)
            }
        },
        Step::FullDefault => Some(Brightness::DEFAULT),
        _ => None,
    };
    if step != Step::LinkOnly {
        println!("panel off: {:?}", s6e8fa0::power_off(&dsim));
    }
    fimd::stop();
    if step == Step::PanelOnly {
        // The panel must leave reset with the clock lane in LP-11 (measured: keys 8 and 9).
        dsim.set_hs_clock(false);
        s6e8fa0::reset();
        dsim.set_hs_clock(true);
        println!("panel reset, HS clock off during it");
    } else {
        let begin = mct.micros();
        let result = if step == Step::LinkOnly { dsim.init(&dsim::GT_I9500_TIMING, || {}) } else { dsim.init(&dsim::GT_I9500_TIMING, s6e8fa0::reset) };
        println!("Dsim::init: {:?} in {} us", result, mct.micros() - begin);
        if result.is_err() {
            dump("DSIM after the failed init:");
            return;
        }
        fimd::reset_path_fifo();
        mct.delay_ms(18);
    }
    if step != Step::LinkOnly {
        println!("panel power on: {:?}", s6e8fa0::power_on(&dsim, brightness.as_ref()));
    }
    mode("after on, FIMD stopped");
    fimd::start();
    mct.delay_ms(100);
    activity("after");
    mode("after on, FIMD running");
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
    read_panel();
    mode("as the bootloader left it");
    done(&mct, Some(fb))
}

fn done(mct: &Mct, fb: Option<Framebuffer>) -> ! {
    println!("Keys (restart with r between them, each starts from SBOOT's display):");
    println!("  1 panel only: panel reset + power-on commands, DSI master untouched");
    println!("  2 link only: DSI master from reset + path FIFO reset, panel untouched");
    println!("  3 both, no brightness registers");
    println!("  4 both, writing back the brightness registers read before the reset");
    println!("  5 both, with the kernel's reference gamma");
    println!("  6 panel off, then the full power-on commands (no reset, link as it is)");
    println!("  7 panel off, then only sleep out + display on (no reset, link as it is)");
    println!("  8 panel reset, then only sleep out + display on (link as it is)");
    println!("  9 as 8, with the HS clock off (clock lane LP-11) during the reset");
    println!("  0 as 9, and the commands after the reset in low-power mode");
    println!("  m panel power mode");
    println!("  b panel off, r restart, d download mode");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            key @ (b'0'..=b'9') => {
                let step = match key {
                    b'1' => Step::PanelOnly,
                    b'2' => Step::LinkOnly,
                    b'3' => Step::Full,
                    b'4' => Step::FullReadBack,
                    b'5' => Step::FullDefault,
                    b'6' => Step::OffOn,
                    b'7' => Step::OffMinimal,
                    b'8' => Step::ResetMinimal,
                    b'9' => Step::ResetClockOff,
                    _ => Step::ResetClockOffLp,
                };
                run(mct, step);
                if let Some(fb) = fb {
                    bars(&fb);
                    square(&fb);
                }
            }
            b'm' => mode("now"),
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
