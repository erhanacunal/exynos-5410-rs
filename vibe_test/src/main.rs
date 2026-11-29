//! Sets the vibration motor up ([`Vibrator`]) and runs it from the console.
//!
//! At start: everything the motor depends on as SBOOT left it (LDO14, the MAX77803's `LSCNFG`
//! and haptic registers, GPB2(0), PWM timer 0), then [`Vibrator::init`] and the same again.
//!
//! Keys: `1` short (30 ms), `2` long (500 ms), `3` a pattern, `o` on / off, `+` and `-` the
//! strength by 10 (then a 90 ms buzz), `s` prints the state, `r` restarts, `d` download mode.
//! The volume keys step the strength too, home buzzes 30 ms.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::gpio::keys;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::vibrator::{self, Vibrator};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

const SHORT_MS: u64 = 30;
const LONG_MS: u64 = 500;
/// On, off, on, off...: three short, one long.
const PATTERN: [u64; 7] = [40, 80, 40, 80, 40, 200, 300];

fn print_state(label: &str) {
    let state = vibrator::state();
    println!("{}:", label);
    match state.supply {
        Ok(ldo) => println!("  LDO{} {:#04x} {:?} {} mV", ldo.number, ldo.raw, ldo.mode, ldo.millivolts),
        Err(error) => println!("  LDO{} read failed: {:?}", vibrator::LDO_MOTOR, error),
    }
    println!("  MAX77803 LSCNFG {:02x?}", state.lscnfg);
    println!("  haptic STATUS..REV {:02x?}", state.haptic);
    println!("  GPB2(0) function {} pull {}", state.pin.0, state.pin.1);
    let pwm = state.pwm;
    println!(
        "  PWM clock {} TCFG0 {:#010x} TCFG1 {:#010x} TCON {:#010x} TCNTB0 {} TCMPB0 {} TCNTO0 {}",
        pwm.clock_on as u8, pwm.tcfg0, pwm.tcfg1, pwm.tcon, pwm.tcntb, pwm.tcmpb, pwm.tcnto
    );
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== vibe_test ===");
    mmu::enable();

    print_state("as SBOOT left it");
    let mut motor = Vibrator::new();
    let begin = mct.micros();
    let info = motor.init();
    println!("Vibrator::init in {} us: {:x?}", mct.micros() - begin, info);
    print_state("after init");
    let begin = mct.micros();
    println!("pulse {} ms: {:?}, took {} us", SHORT_MS, motor.pulse(SHORT_MS), mct.micros() - begin - SHORT_MS * 1000);

    println!("Keys: 1 short, 2 long, 3 pattern, o on/off, + - strength, s state, r restart, d download");
    println!("      volume up/down strength, home short");
    let uart = console::uart();
    let buttons = [keys::VOLUME_UP, keys::VOLUME_DOWN, keys::HOME];
    let mut held = [false; 3];
    loop {
        let mut key = uart.try_read_byte();
        for (i, pin) in buttons.iter().enumerate() {
            let down = !pin.read();
            if down && !held[i] {
                key = Some(b"+-1"[i]);
            }
            held[i] = down;
        }
        match key {
            Some(b'1') => println!("short: {:?}", motor.pulse(SHORT_MS)),
            Some(b'2') => println!("long: {:?}", motor.pulse(LONG_MS)),
            Some(b'3') => println!("pattern: {:?}", motor.play(&PATTERN)),
            Some(b'o') => {
                if motor.is_running() {
                    println!("off: {:?}", motor.off());
                } else {
                    println!("on: {:?}", motor.on());
                }
            }
            Some(b'+') | Some(b'-') => {
                let strength = if key == Some(b'+') {
                    (motor.strength() + 10).min(100)
                } else {
                    motor.strength().saturating_sub(10)
                };
                let ticks = motor.set_strength(strength);
                println!(
                    "strength {} (duty {} ns), period/duty ticks {:?}",
                    strength,
                    vibrator::duty_ns(strength),
                    ticks
                );
                if !motor.is_running() {
                    let _ = motor.pulse(SHORT_MS * 3);
                }
            }
            Some(b's') => print_state("now"),
            Some(b'r') => {
                let _ = motor.off();
                pmu::restart(BootMode::Normal)
            }
            Some(b'd') => {
                let _ = motor.off();
                pmu::restart(BootMode::Download)
            }
            _ => {}
        }
        mct.delay_ms(10);
    }
}
