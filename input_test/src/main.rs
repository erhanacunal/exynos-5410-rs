//! A finger painting program on [`input`](exynos_5410_rs::input): everything arrives as
//! events, and the core sleeps in `wfi` in between.
//!
//! - Fingers draw, each in its own colour, joining successive positions with a line.
//! - Volume up and down step the brightness; home clears the screen; power turns the display
//!   off and on again (its PMIC supplies too).
//! - Menu makes the brush smaller, back larger; holding both turns the touch key LEDs off,
//!   pressing either again turns them on.
//! - A finger going down and a key going down buzz the vibration motor for 20 ms.
//! - On the console: `v` the buzz off and on, `s` statistics, `c` clear, `r` restart,
//!   `d` download mode.
//!
//! Measured: all of it works; the touch screen keeps working after the display's power cycle
//! (README).
//!
//! Each finger going down or up and each key is printed with its time; moves are counted.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::fimd::Framebuffer;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s6e8fa0::{self, Brightness, aid};
use exynos_5410_rs::drivers::synaptics::MAX_FINGERS;
use exynos_5410_rs::input::{Button, Config, EventKind, Input, Phase};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::vibrator::Vibrator;
use exynos_5410_rs::{BootArgs, irq, mmu, println};

exynos_5410_rs::entry!(main);

const FB: Framebuffer = Framebuffer::new(0x6800_0000, display::WIDTH, display::HEIGHT);
const BACKGROUND: u32 = 0x101010;
const COLORS: [u32; MAX_FINGERS] =
    [0xFF4040, 0x40FF40, 0x4080FF, 0xFFFF40, 0xFF40FF, 0x40FFFF, 0xFF8000, 0xFFFFFF, 0x8040FF, 0x80FF80];
const BRUSHES: [u32; 5] = [4, 8, 16, 32, 64];
/// The buzz on a finger or key going down, ms.
const BUZZ_MS: u64 = 20;

fn clear() {
    FB.clear(BACKGROUND);
    FB.flush();
}

fn dot(x: i32, y: i32, size: u32, color: u32) {
    let half = size as i32 / 2;
    let x0 = (x - half).max(0) as u32;
    let y0 = (y - half).max(0) as u32;
    FB.fill_rect(x0, y0, size, size, color);
}

/// A line of dots from `a` to `b`, spaced a quarter of the brush apart; flushes the rows.
fn line(a: (i32, i32), b: (i32, i32), size: u32, color: u32) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let steps = (dx.abs().max(dy.abs()) / (size as i32 / 4).max(1)).max(1);
    for i in 0..=steps {
        dot(a.0 + dx * i / steps, a.1 + dy * i / steps, size, color);
    }
    let top = a.1.min(b.1) - size as i32;
    let height = (a.1 - b.1).unsigned_abs() + 2 * size;
    FB.flush_rows(top.max(0) as u32, height);
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== input_test ===");
    mmu::enable();

    let calibration = s6e8fa0::read_calibration(&Dsim::new()).ok();
    let mut level = aid::level_for_brightness(143);
    clear();
    println!("display::init: {:?}", display::init(&FB, calibration.as_ref(), level));

    irq::init();
    let begin = mct.micros();
    let mut input = Input::start(Config::default());
    println!("Input::start in {} us: {:?}", mct.micros() - begin, input.started());
    if let Some(f12) = input.touch_sensor() {
        println!("touch: {} slots, {} x {}", f12.fingers, f12.max_x, f12.max_y);
    }
    let mut motor = Vibrator::new();
    let mut buzz = motor.init().is_ok();
    println!("Vibrator::init: {}", if buzz { "ok" } else { "failed, no buzz" });
    irq::enable();
    println!("Draw. Volume: brightness, home: clear, power: display off/on, menu/back: brush size.");
    println!("Console: v buzz off/on, s statistics, c clear, r restart, d download");

    let mut last: [Option<(i32, i32)>; MAX_FINGERS] = [None; MAX_FINGERS];
    let mut brush = 2usize;
    let mut moves = 0u32;
    let mut display_on = true;
    loop {
        let event = input.wait();
        let ms = event.time_us / 1000;
        match event.kind {
            EventKind::Touch { slot, phase, x, y } => {
                let slot = slot as usize;
                let point = (x as i32, y as i32);
                match phase {
                    Phase::Down => {
                        println!("{} ms: finger {} down at {}, {}", ms, slot, x, y);
                        if buzz && motor.pulse(BUZZ_MS).is_err() {
                            println!("  buzz failed");
                        }
                        if display_on {
                            line(point, point, BRUSHES[brush], COLORS[slot]);
                        }
                        last[slot] = Some(point);
                    }
                    Phase::Move => {
                        moves += 1;
                        if display_on {
                            line(last[slot].unwrap_or(point), point, BRUSHES[brush], COLORS[slot]);
                        }
                        last[slot] = Some(point);
                    }
                    Phase::Up => {
                        println!("{} ms: finger {} up at {}, {}", ms, slot, x, y);
                        last[slot] = None;
                    }
                }
            }
            EventKind::Button { button, pressed } => {
                println!("{} ms: {:?} {}", ms, button, if pressed { "down" } else { "up" });
                if !pressed {
                    continue;
                }
                if buzz && motor.pulse(BUZZ_MS).is_err() {
                    println!("  buzz failed");
                }
                match button {
                    Button::VolumeUp | Button::VolumeDown => {
                        let Some(calibration) = &calibration else { continue };
                        level = if button == Button::VolumeUp {
                            (level + 1).min(aid::LEVEL_COUNT - 1)
                        } else {
                            level.saturating_sub(1)
                        };
                        let result = Brightness::level(calibration, level).write(&Dsim::new());
                        println!("  brightness {} nit: {:?}", aid::nit(level), result);
                    }
                    Button::Home => clear(),
                    Button::Power => {
                        if display_on {
                            println!("  display::power_off: {:?}", display::power_off());
                        } else {
                            clear();
                            println!(
                                "  display::power_on: {:?}",
                                display::power_on(&FB, calibration.as_ref(), level)
                            );
                        }
                        display_on = !display_on;
                    }
                    Button::Menu | Button::Back => {
                        if input.is_down(Button::Menu) && input.is_down(Button::Back) {
                            println!("  touch key LEDs off: {:?}", input.set_touch_key_leds(false));
                        } else {
                            let _ = input.set_touch_key_leds(true);
                            brush = if button == Button::Menu {
                                brush.saturating_sub(1)
                            } else {
                                (brush + 1).min(BRUSHES.len() - 1)
                            };
                            println!("  brush {} px", BRUSHES[brush]);
                        }
                    }
                }
            }
            EventKind::Console(byte) => match byte {
                b'v' => {
                    buzz = !buzz;
                    println!("buzz {}", if buzz { "on" } else { "off" });
                }
                b's' => {
                    println!("{} ms: {} moves, errors {:?}", ms, moves, input.errors());
                    let (unhandled, id) = irq::unhandled();
                    println!("  unhandled interrupts {} (last ID {}), spurious {}", unhandled, id, irq::spurious());
                }
                b'c' => clear(),
                b'r' => pmu::restart(BootMode::Normal),
                b'd' => pmu::restart(BootMode::Download),
                _ => {}
            },
        }
    }
}
