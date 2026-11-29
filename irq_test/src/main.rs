//! Takes everything the touch test polled as interrupts, and idles in `wfi` between them.
//!
//! Sources, each with its handler (which only clears the source and records the event; the
//! main loop does the rest):
//!
//! - the MCT local timer of core 0, 100 times a second (SPI 120);
//! - the console's receive interrupt (UART2, SPI 53): typed keys;
//! - the phone's keys as wake-up interrupts on both edges: volume up and down (GPX0(2-3),
//!   EINT2-3, combiner group 25), home (GPX0(5), EINT5, group 26), power (GPX2(2), EINT18, the
//!   shared EINT16-31 SPI);
//! - the touch screen's attention (GPX1(6), EINT14, group 31), level low: the handler masks it,
//!   the main loop reads the fingers, then clears and unmasks it;
//! - the touch keys' interrupt (GPH1(3), grouped interrupt 20 of the "right top" block, SPI
//!   45), falling edge.
//!
//! Every 10 s: the loop's wake-ups, the ticks, each source's count, unhandled and spurious
//! interrupts. A key press, a touch key and each finger going down or up are printed; fingers
//! are drawn as in the touch test.
//!
//! Measured: every source arrives, no unhandled or spurious interrupt; the loop wakes about
//! 100 times a second with nothing touched (README).
//!
//! Keys typed: `s` statistics now, `c` clears the screen, `r` restarts, `d` download mode.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, AtomicU8, AtomicUsize, Ordering};

use exynos_5410_rs::drivers::combiner;
use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::eint::{Eint, Trigger};
use exynos_5410_rs::drivers::fimd::Framebuffer;
use exynos_5410_rs::drivers::gpio::{Pull, keys};
use exynos_5410_rs::drivers::mct::{LocalTimer, Mct};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s6e8fa0::{self, aid};
use exynos_5410_rs::drivers::synaptics::{self, F12, Finger, Function, MAX_FINGERS, MAX_FUNCTIONS, Touch};
use exynos_5410_rs::drivers::touchkey::{self, Key, TouchKey};
use exynos_5410_rs::drivers::uart::UartId;
use exynos_5410_rs::{BootArgs, console, irq, mmu, println, soc};

exynos_5410_rs::entry!(main);

const FB: Framebuffer = Framebuffer::new(0x6800_0000, display::WIDTH, display::HEIGHT);
const BACKGROUND: u32 = 0x101010;
const COLORS: [u32; MAX_FINGERS] =
    [0xFF4040, 0x40FF40, 0x4080FF, 0xFFFF40, 0xFF40FF, 0x40FFFF, 0xFF8000, 0xFFFFFF, 0x8040FF, 0x80FF80];
const DOT: u32 = 24;
/// Timer ticks per second.
const TICK_HZ: u32 = 100;

/// The phone's keys: name, wake-up interrupt, pull (the board file pulls the volume keys up).
const KEYS: [(&str, Eint, Pull); 4] = [
    ("volume up", Eint::of(keys::VOLUME_UP), Pull::Up),
    ("volume down", Eint::of(keys::VOLUME_DOWN), Pull::Up),
    ("home", Eint::of(keys::HOME), Pull::None),
    ("power", Eint::of(keys::POWER), Pull::None),
];

// Events from the handlers to the main loop.
static TICKS: AtomicU32 = AtomicU32::new(0);
/// Bit per entry of `KEYS`: it changed.
static KEY_EVENTS: AtomicU32 = AtomicU32::new(0);
static TOUCH_EVENT: AtomicU32 = AtomicU32::new(0);
static TOUCHKEY_EVENT: AtomicU32 = AtomicU32::new(0);

// Bytes from the console, a single-producer (handler) single-consumer (main loop) ring.
const RING: usize = 64;
static RX: [AtomicU8; RING] = [const { AtomicU8::new(0) }; RING];
static RX_HEAD: AtomicUsize = AtomicUsize::new(0);
static RX_TAIL: AtomicUsize = AtomicUsize::new(0);
static RX_DROPPED: AtomicU32 = AtomicU32::new(0);

fn on_tick(_id: u16) {
    LocalTimer::new(0).clear_interrupt();
    TICKS.fetch_add(1, Ordering::Release);
}

fn on_uart(_id: u16) {
    let uart = console::uart();
    while let Some(byte) = uart.try_read_byte() {
        let head = RX_HEAD.load(Ordering::Relaxed);
        let next = (head + 1) % RING;
        if next == RX_TAIL.load(Ordering::Acquire) {
            RX_DROPPED.fetch_add(1, Ordering::Relaxed);
        } else {
            RX[head].store(byte, Ordering::Relaxed);
            RX_HEAD.store(next, Ordering::Release);
        }
    }
    uart.clear_rx_interrupt();
}

fn take_byte() -> Option<u8> {
    let tail = RX_TAIL.load(Ordering::Relaxed);
    if tail == RX_HEAD.load(Ordering::Acquire) {
        return None;
    }
    let byte = RX[tail].load(Ordering::Relaxed);
    RX_TAIL.store((tail + 1) % RING, Ordering::Release);
    Some(byte)
}

/// Serves every wake-up interrupt: the keys' and the touch screen's.
fn on_eint(_id: u16) {
    for (i, (_, line, _)) in KEYS.iter().enumerate() {
        if line.is_pending() {
            line.clear();
            KEY_EVENTS.fetch_or(1 << i, Ordering::Release);
        }
    }
    let attention = synaptics::ATTENTION_LINE;
    if attention.is_pending() && !attention.is_masked() {
        // Level low: stays asserted until the main loop has read the controller.
        attention.mask();
        attention.clear();
        TOUCH_EVENT.fetch_add(1, Ordering::Release);
    }
}

fn on_gpio_rt(_id: u16) {
    let line = touchkey::INTERRUPT_LINE;
    if line.is_pending() {
        line.clear();
        TOUCHKEY_EVENT.fetch_add(1, Ordering::Release);
    }
}

struct TouchState {
    f01: Function,
    f12: F12,
}

fn touch_setup(touch: &Touch) -> Option<TouchState> {
    println!("Touch::power_on: {:?}", touch.power_on());
    let mut functions = [Function::default(); MAX_FUNCTIONS];
    let count = touch.scan(&mut functions).ok()?;
    let find = |n| functions[..count].iter().find(|f| f.number == n).copied();
    let f01 = find(0x01)?;
    let f12 = touch.setup_f12(&find(0x12)?).ok()?;
    println!("touch: {} functions, F12 {} fingers, {} x {}", count, f12.fingers, f12.max_x, f12.max_y);
    Some(TouchState { f01, f12 })
}

fn key_bar(key: Key, pressed: bool) {
    let width = display::WIDTH / 2 - 40;
    let x = match key {
        Key::Menu => 20,
        Key::Back => display::WIDTH / 2 + 20,
    };
    let color = match (key, pressed) {
        (_, false) => BACKGROUND,
        (Key::Menu, true) => 0x40C0FF,
        (Key::Back, true) => 0xFFC040,
    };
    let y = display::HEIGHT - 60;
    FB.fill_rect(x, y, width, 40, color);
    FB.flush_rows(y, 40);
}

const SOURCES: [(&str, u16); 7] = [
    ("tick (MCT L0)", soc::MCT_LOCAL0_IRQ),
    ("console (UART2)", soc::UART0_IRQ + 2),
    ("EINT2-3 (group 25)", combiner::gic_irq(25)),
    ("EINT5 (group 26)", combiner::gic_irq(26)),
    ("EINT14 (group 31)", combiner::gic_irq(31)),
    ("EINT16-31", exynos_5410_rs::drivers::eint::EINT16_31_IRQ),
    ("GPIO right top", 32 + 45),
];

fn statistics(wakeups: u32) {
    print_counts(wakeups);
    let (unhandled, last) = irq::unhandled();
    println!(
        "  unhandled {} (last ID {}), spurious {}, console bytes dropped {}",
        unhandled,
        last,
        irq::spurious(),
        RX_DROPPED.load(Ordering::Relaxed)
    );
}

fn print_counts(wakeups: u32) {
    println!("wake-ups {}, ticks {}", wakeups, TICKS.load(Ordering::Relaxed));
    for (name, id) in SOURCES {
        println!("  {:20} ID {:3}: {}", name, id, irq::count(id));
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== irq_test ===");
    mmu::enable();

    let calibration = s6e8fa0::read_calibration(&Dsim::new()).ok();
    FB.clear(BACKGROUND);
    FB.flush();
    println!("display::init: {:?}", display::init(&FB, calibration.as_ref(), aid::level_for_brightness(143)));
    let touch = Touch::new();
    let state = touch_setup(&touch);
    let mut keys_controller = TouchKey::new();
    let keys_info = keys_controller.power_on();
    println!("TouchKey::power_on: {:02x?}", keys_info);
    if keys_info.is_ok() {
        let _ = keys_controller.set_led(true);
    }

    // Interrupts: everything off first, then each source.
    irq::init();
    combiner::disable_all();
    let uart = console::uart();
    uart.mask_interrupts();

    irq::register(soc::MCT_LOCAL0_IRQ, on_tick);
    LocalTimer::new(0).start_periodic(soc::MCT_CLOCK_HZ / TICK_HZ);

    irq::register(UartId::Uart2.irq(), on_uart);
    uart.enable_rx_interrupt();

    for (_, line, pull) in KEYS {
        line.configure(Trigger::BothEdges, pull);
        irq::register(line.gic_irq(), on_eint);
        line.unmask();
    }
    if state.is_some() {
        let attention = synaptics::ATTENTION_LINE;
        attention.configure(Trigger::LevelLow, Pull::Up);
        irq::register(attention.gic_irq(), on_eint);
        attention.unmask();
    }
    if keys_info.is_ok() {
        let line = touchkey::INTERRUPT_LINE;
        line.configure(Trigger::FallingEdge, Pull::None);
        irq::register(line.gic_irq(), on_gpio_rt);
        line.unmask();
    }
    for (name, line, _) in KEYS {
        println!("{}: EINT{} -> ID {}, trigger {}, level {}", name, line.number(), line.gic_irq(), line.trigger(), line.pin().read() as u8);
    }
    println!(
        "touch attention: EINT{} -> ID {}, level {}; touch keys: ID {}, level {}",
        synaptics::ATTENTION_LINE.number(),
        synaptics::ATTENTION_LINE.gic_irq(),
        synaptics::ATTENTION.read() as u8,
        touchkey::INTERRUPT_LINE.gic_irq(),
        touchkey::INTERRUPT.read() as u8
    );
    for group in [25, 26, 31] {
        println!("combiner group {}: enabled {:#04x}, status {:#04x}", group, combiner::enabled(group), combiner::status(group));
    }
    println!("Keys: s statistics, c clear, r restart, d download");
    irq::enable();

    let mut fingers = [Finger::default(); MAX_FINGERS];
    let mut previous = [Finger::default(); MAX_FINGERS];
    let mut held = [false; 2];
    let mut pressed = [false; KEYS.len()];
    let mut wakeups = 0u32;
    let mut next_report = 10 * TICK_HZ;
    loop {
        irq::wait();
        wakeups += 1;

        while let Some(byte) = take_byte() {
            match byte {
                b's' => statistics(wakeups),
                b'c' => {
                    FB.clear(BACKGROUND);
                    FB.flush();
                }
                b'r' => pmu::restart(BootMode::Normal),
                b'd' => pmu::restart(BootMode::Download),
                _ => {}
            }
        }

        let changed = KEY_EVENTS.swap(0, Ordering::Acquire);
        for (i, (name, line, _)) in KEYS.iter().enumerate() {
            if changed & (1 << i) != 0 {
                let down = !line.pin().read();
                if down != pressed[i] {
                    pressed[i] = down;
                    println!("key {} {}", name, if down { "down" } else { "up" });
                }
            }
        }

        if TOUCHKEY_EVENT.swap(0, Ordering::Acquire) != 0 {
            match keys_controller.read_events() {
                Ok((events, raw)) => {
                    for event in events.into_iter().flatten() {
                        let i = event.key as usize;
                        if held[i] != event.pressed {
                            held[i] = event.pressed;
                            println!("touch key {:?} {} ({:#04x})", event.key, if event.pressed { "down" } else { "up" }, raw);
                            key_bar(event.key, event.pressed);
                        }
                    }
                }
                Err(error) => println!("touch key read failed: {:?}", error),
            }
        }

        if TOUCH_EVENT.swap(0, Ordering::Acquire) != 0
            && let Some(s) = &state
        {
            let status = touch.interrupt_status(&s.f01).unwrap_or(0);
            if status & 0x04 != 0 && touch.read_fingers(&s.f12, &mut fingers).is_ok() {
                for (i, (finger, before)) in fingers.iter().zip(previous.iter()).enumerate() {
                    if finger.is_down() {
                        let x = (finger.x as u32).min(display::WIDTH - 1);
                        let y = (finger.y as u32).min(display::HEIGHT - 1);
                        FB.fill_rect(x.saturating_sub(DOT / 2), y.saturating_sub(DOT / 2), DOT, DOT, COLORS[i]);
                        FB.flush_rows(y.saturating_sub(DOT / 2), DOT);
                    }
                    if finger.is_down() != before.is_down() {
                        let f = if finger.is_down() { finger } else { before };
                        println!("finger {} {} at {}, {}", i, if finger.is_down() { "down" } else { "up" }, f.x, f.y);
                    }
                }
                previous = fingers;
            }
            let attention = synaptics::ATTENTION_LINE;
            attention.clear();
            attention.unmask();
        }

        if TICKS.load(Ordering::Acquire) >= next_report {
            next_report += 10 * TICK_HZ;
            statistics(wakeups);
        }
    }
}
