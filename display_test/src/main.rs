//! Reads the display state the bootloader leaves (FIMD1, the DSI master, the display path),
//! measures the refresh rate, then draws into the bootloader's framebuffer: colour bars with a
//! white border, then a square moving across the screen, one step per frame.
//!
//! The bars, left to right, should be white, yellow, cyan, green, magenta, red, blue, black;
//! red and blue swapped means the pixel format is `0x00BBGGRR`.
//!
//! Keys afterwards: `r` restart, `d` restart into download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::fimd::{self, Framebuffer, Window};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::dsim;
use exynos_5410_rs::{BootArgs, console, mmu, println, soc};

exynos_5410_rs::entry!(main);

const BARS: [u32; 8] = [0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF00, 0xFF00FF, 0xFF0000, 0x0000FF, 0x000000];
const SQUARE: u32 = 200;
const BORDER: u32 = 8;
/// Polls of `VIDCON1` before a frame is given up on: far more than one frame takes.
const VSYNC_POLLS: u32 = 5_000_000;

fn report() {
    println!("CLKGATE_IP_DISP1 {:#010x}", fimd::clock_gate());
    let (cfg, bypass) = fimd::path();
    println!("DISP1BLK_CFG {:#010x}: FIMD1 -> {}", cfg, if bypass { "DSIM1 directly" } else { "mDNIe -> DSIM1" });

    println!("FIMD1 at {:#x}:", soc::FIMD1_BASE);
    println!("  VIDCON0 {:#010x} (enabled {}, DSI_EN {})  VIDOUT_CON {:#010x}", fimd::vidcon0(), fimd::is_enabled(), fimd::dsi_enabled(), fimd::vidout_con());
    println!("  VIDCON1 {:#010x}: line {}, {:?}", fimd::vidcon1(), fimd::line(), fimd::phase());
    let [t0, t1, t2] = fimd::vidtcon();
    println!("  VIDTCON0 {:#010x} VIDTCON1 {:#010x} VIDTCON2 {:#010x}", t0, t1, t2);
    let t = fimd::timing();
    println!("  timing {}x{}, h bp {} fp {} sw {}, v bp {} fp {} sw {}", t.width, t.height, t.hbp, t.hfp, t.hsw, t.vbp, t.vfp, t.vsw);
    println!("  SHADOWCON {:#010x}", fimd::shadowcon());
    for window in Window::all() {
        let (a, b) = window.osd();
        let (start, end, size) = window.buffer_registers();
        let (x, y, w, h) = window.rect();
        println!(
            "  win{}: WINCON {:#010x} (on {}, BPP mode {:#x}) OSD {:#010x} {:#010x} = {}x{} at {},{}; buffer {:#010x}..{:#010x} size {:#010x}",
            window.index(), window.wincon(), window.is_enabled(), window.bpp_mode(), a, b, w, h, x, y, start, end, size
        );
    }

    println!("DSIM1 at {:#x}:", soc::DSIM1_BASE);
    for (name, offset) in dsim::REGISTERS {
        if dsim::is_plain(offset) {
            println!("  {:9} {:#010x}", name, dsim::read(offset));
        }
    }
    let (w, h) = dsim::resolution();
    println!("  resolution {}x{}", w, h);
}

/// Frames per second over one second, as hundredths.
fn refresh_rate(mct: &Mct) -> Option<u64> {
    if !fimd::wait_vsync(VSYNC_POLLS) {
        return None;
    }
    let begin = mct.micros();
    let mut frames = 0u64;
    while mct.micros() - begin < 1_000_000 {
        if !fimd::wait_vsync(VSYNC_POLLS) {
            return None;
        }
        frames += 1;
    }
    Some(frames * 100_000_000 / (mct.micros() - begin))
}

fn bars(fb: &Framebuffer) {
    let width = fb.width / BARS.len() as u32;
    for (i, &color) in BARS.iter().enumerate() {
        let x = i as u32 * width;
        let w = if i == BARS.len() - 1 { fb.width - x } else { width };
        fb.fill_rect(x, 0, w, fb.height, color);
    }
    fb.fill_rect(0, 0, fb.width, BORDER, 0xFFFFFF);
    fb.fill_rect(0, fb.height - BORDER, fb.width, BORDER, 0xFFFFFF);
    fb.fill_rect(0, 0, BORDER, fb.height, 0xFFFFFF);
    fb.fill_rect(fb.width - BORDER, 0, BORDER, fb.height, 0xFFFFFF);
    fb.flush();
}

/// Moves a square down the middle of the screen, one step per frame. Returns the frames
/// drawn and the microseconds they took.
fn animate(fb: &Framebuffer, mct: &Mct) -> (u32, u64) {
    let x = (fb.width - SQUARE) / 2;
    let step = 8;
    let begin = mct.micros();
    let mut frames = 0;
    let mut y = BORDER;
    while y + SQUARE + step < fb.height - BORDER {
        fimd::wait_vsync(VSYNC_POLLS);
        fb.fill_rect(x, y, SQUARE, step, 0x404040);
        fb.fill_rect(x, y + step, SQUARE, SQUARE, 0xFF8000);
        fb.flush_rows(y, SQUARE + step);
        y += step;
        frames += 1;
    }
    (frames, mct.micros() - begin)
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== display_test ===");
    report();

    match refresh_rate(&mct) {
        Some(rate) => {
            let pixels = fimd::timing().pixels_per_frame() as u64;
            println!("refresh {}.{:02} Hz, pixel clock ~{} kHz", rate / 100, rate % 100, pixels * rate / 100_000);
        }
        None => println!("refresh: no vertical sync seen (stopped, or command mode)"),
    }

    let found = Window::all().find_map(|w| w.framebuffer().map(|fb| (w, fb)));
    let Some((window, fb)) = found else {
        println!("no window on with a 32-bit buffer: nothing to draw into");
        done()
    };
    println!(
        "drawing into win{}: {:#x} ({}), {}x{}, stride {} bytes",
        window.index(), fb.base, if fb.base == soc::BOOTLOADER_FB { "the bootloader's framebuffer" } else { "not s3cfb.bootloaderfb" }, fb.width, fb.height, fb.stride
    );

    mmu::enable();
    let begin = mct.micros();
    bars(&fb);
    println!("colour bars in {} us: white yellow cyan green magenta red blue black, white border", mct.micros() - begin);
    mct.delay_ms(3000);

    let (frames, us) = animate(&fb, &mct);
    println!("moved a square over {} frames in {} ms", frames, us / 1000);
    done()
}

fn done() -> ! {
    println!("display_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
