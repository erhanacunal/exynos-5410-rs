//! Powers the touch screen up with this crate's code, finds its RMI4 functions and shows the
//! fingers: printed on the console and drawn on the display.
//!
//! At start: the touch supplies (LDO17, LDO32, and LDO25 which the display shares) and I2C0's
//! pins and registers as SBOOT left them. Then [`Touch::power_on`], the PDT scan, F01's product
//! ID, [`Touch::setup_f12`], and [`display::init`] with a buffer of our own.
//!
//! The loop polls F01's interrupt status every few milliseconds (and counts how often the
//! attention line, GPX1(6), was low), reads the finger slots when F12 has data, draws each
//! finger in its own colour and prints a line when a finger goes down or up.
//!
//! Measured: the controller answers after power-on (product ID `SY 01`; F34, F01, F12, F54,
//! F55, F51), F12 reports 1079 x 1919, and the fingers are drawn where they touch.
//!
//! Keys: `c` clears the screen, `p` turns the touch supplies off and on, `s` scans and sets up
//! again, `i` prints I2C0's registers, `r` restarts, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::fimd::Framebuffer;
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::{self, S2mps11};
use exynos_5410_rs::drivers::s6e8fa0::{self, aid};
use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::gpio;
use exynos_5410_rs::drivers::synaptics::{self, F12, Finger, Function, MAX_FINGERS, MAX_FUNCTIONS, Touch};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// Our buffer: free DRAM above SBOOT's (0x67000000, 8 MiB).
const FB: Framebuffer = Framebuffer::new(0x6800_0000, display::WIDTH, display::HEIGHT);
const BACKGROUND: u32 = 0x101010;
const COLORS: [u32; MAX_FINGERS] =
    [0xFF4040, 0x40FF40, 0x4080FF, 0xFFFF40, 0xFF40FF, 0x40FFFF, 0xFF8000, 0xFFFFFF, 0x8040FF, 0x80FF80];
const DOT: u32 = 24;
/// How often the interrupt status is polled, ms.
const POLL_MS: u64 = 5;

fn supplies(label: &str) {
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    for number in [s2mps11::LDO_TOUCH_1V8, s2mps11::LDO_TSP_AVDD, s2mps11::LDO_LCD_1V8] {
        match pmic.ldo(number) {
            Ok(ldo) => println!("{}: LDO{} {:#04x} {:?} {} mV", label, number, ldo.raw, ldo.mode, ldo.millivolts),
            Err(error) => println!("{}: LDO{} read failed: {:?}", label, number, error),
        }
    }
}

fn pins(label: &str) {
    let sda = gpio::GPB3.pin(0);
    let scl = gpio::GPB3.pin(1);
    let att = synaptics::ATTENTION;
    println!(
        "{}: SDA fn {} pull {} level {}, SCL fn {} pull {} level {}, attention fn {:#x} pull {} level {}",
        label,
        sda.function(),
        sda.pull_bits(),
        sda.read() as u8,
        scl.function(),
        scl.pull_bits(),
        scl.read() as u8,
        att.function(),
        att.pull_bits(),
        att.read() as u8
    );
}

fn registers(touch: &Touch) {
    for (name, value) in touch.bus().registers() {
        println!("  {:8} {:#010x}", name, value);
    }
}

/// The controller as the loop uses it.
struct Setup {
    f01: Function,
    f12: F12,
    /// F12's bits in F01's interrupt status.
    f12_mask: u8,
}

fn setup(touch: &Touch) -> Option<Setup> {
    let mut functions = [Function::default(); MAX_FUNCTIONS];
    let count = match touch.scan(&mut functions) {
        Ok(n) => n,
        Err(error) => {
            println!("PDT scan failed: {:?}", error);
            return None;
        }
    };
    println!("PDT: {} functions", count);
    for f in &functions[..count] {
        println!(
            "  F{:02x} v{} query {:#06x} command {:#06x} control {:#06x} data {:#06x} interrupts {} from bit {}",
            f.number, f.version, f.query, f.command, f.control, f.data, f.interrupt_sources, f.interrupt_bit
        );
    }
    let found = |number| functions[..count].iter().find(|f| f.number == number).copied();
    let Some(f01) = found(0x01) else {
        println!("no F01");
        return None;
    };
    match touch.product_id(&f01) {
        Ok(id) => {
            let length = id.iter().position(|&b| b == 0).unwrap_or(id.len());
            println!("product ID {:?} ({:02x?})", core::str::from_utf8(&id[..length]).unwrap_or("?"), id);
        }
        Err(error) => println!("product ID read failed: {:?}", error),
    }
    let mut status = [0u8; 2];
    match touch.read(f01.data, &mut status) {
        Ok(()) => println!("F01 device status {:#04x}, interrupt status {:#04x}", status[0], status[1]),
        Err(error) => println!("F01 status read failed: {:?}", error),
    }
    let Some(f12_function) = found(0x12) else {
        println!("no F12 (F11 is not handled here)");
        return None;
    };
    let f12 = match touch.setup_f12(&f12_function) {
        Ok(f12) => f12,
        Err(error) => {
            println!("F12 setup failed: {:?}", error);
            return None;
        }
    };
    println!(
        "F12: {} fingers at {:#06x}, max {} x {}, {} rx {} tx",
        f12.fingers, f12.fingers_address, f12.max_x, f12.max_y, f12.rx, f12.tx
    );
    let bits = f12_function.interrupt_bit;
    let f12_mask = if bits < 8 { (((1u16 << f12_function.interrupt_sources) - 1) << bits) as u8 } else { 0 };
    println!("F12 interrupt mask {:#04x}", f12_mask);
    Some(Setup { f01, f12, f12_mask })
}

fn power_on(touch: &Touch, mct: &Mct) -> Option<Setup> {
    let begin = mct.micros();
    let result = touch.power_on();
    println!("Touch::power_on: {:?} in {} us", result, mct.micros() - begin);
    supplies("on");
    pins("on");
    println!("I2C0 at {} Hz", touch.bus().speed_hz());
    result.ok()?;
    setup(touch)
}

fn to_screen(f12: &F12, finger: &Finger) -> (u32, u32) {
    let x = finger.x as u32 * display::WIDTH / (f12.max_x as u32 + 1);
    let y = finger.y as u32 * display::HEIGHT / (f12.max_y as u32 + 1);
    (x.min(display::WIDTH - 1), y.min(display::HEIGHT - 1))
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== touch_test ===");
    mmu::enable();
    supplies("as the bootloader left it");
    pins("as the bootloader left it");
    let touch = Touch::new();
    println!("I2C0 as the bootloader left it:");
    registers(&touch);

    let calibration = s6e8fa0::read_calibration(&Dsim::new()).ok();
    FB.clear(BACKGROUND);
    FB.flush();
    let result = display::init(&FB, calibration.as_ref(), aid::level_for_brightness(143));
    println!("display::init: {:?}", result);

    let mut state = power_on(&touch, &mct);
    println!("Keys: c clear, p touch supplies off and on, s scan again, i I2C0 registers, r restart, d download");

    let uart = console::uart();
    let mut fingers = [Finger::default(); MAX_FINGERS];
    let mut previous = [Finger::default(); MAX_FINGERS];
    let mut attention_low = 0u32;
    let mut polls = 0u32;
    let mut errors = 0u32;
    let mut last_report = mct.micros();
    loop {
        match uart.try_read_byte() {
            Some(b'c') => {
                FB.clear(BACKGROUND);
                FB.flush();
            }
            Some(b'p') => {
                println!("Touch::power_off: {:?}", touch.power_off());
                supplies("off");
                mct.delay_ms(100);
                state = power_on(&touch, &mct);
            }
            Some(b's') => state = setup(&touch),
            Some(b'i') => {
                registers(&touch);
                pins("now");
            }
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
        if mct.micros() - last_report > 10_000_000 {
            println!("{} polls in 10 s, attention low in {}, {} errors", polls, attention_low, errors);
            polls = 0;
            attention_low = 0;
            last_report = mct.micros();
        }
        mct.delay_ms(POLL_MS);
        let Some(s) = &state else { continue };
        polls += 1;
        if !synaptics::ATTENTION.read() {
            attention_low += 1;
        }
        let status = match touch.interrupt_status(&s.f01) {
            Ok(status) => status,
            Err(error) => {
                errors += 1;
                if errors < 10 {
                    println!("interrupt status read failed: {:?}", error);
                }
                continue;
            }
        };
        if status & s.f12_mask == 0 {
            continue;
        }
        if let Err(error) = touch.read_fingers(&s.f12, &mut fingers) {
            errors += 1;
            if errors < 10 {
                println!("finger read failed: {:?}", error);
            }
            continue;
        }
        for (i, (finger, before)) in fingers.iter().zip(previous.iter()).enumerate() {
            if finger.is_down() {
                let (x, y) = to_screen(&s.f12, finger);
                let half = DOT / 2;
                FB.fill_rect(x.saturating_sub(half), y.saturating_sub(half), DOT, DOT, COLORS[i]);
                FB.flush_rows(y.saturating_sub(half), DOT);
            }
            if finger.is_down() != before.is_down() {
                let f = if finger.is_down() { finger } else { before };
                println!(
                    "finger {} {} status {} at {}, {} width {} x {}",
                    i,
                    if finger.is_down() { "down" } else { "up" },
                    f.status,
                    f.x,
                    f.y,
                    f.wx,
                    f.wy
                );
            }
        }
        previous = fingers;
    }
}
