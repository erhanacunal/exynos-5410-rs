//! Reads the battery and the charger, writing nothing to either.
//!
//! At start: the two bit-banged buses' pins as SBOOT left them (the fuel gauge's GPK1(4-5), the
//! MAX77803's GPK2(0-1)) and the fuel gauge's alert line, then the gauge's version and registers
//! ([`Max17048`]) and the charger's status and settings ([`Max77803::charger_status`]).
//!
//! Then one line every 5 s: voltage, state of charge, its rate, whether a cable or a wireless
//! charger gives power, and what the charger is doing.
//!
//! Keys: `s` a line now, `g` the gauge's registers, `c` the charger's, `r` restart,
//! `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::gpio::Pin;
use exynos_5410_rs::drivers::max17048::{self, Max17048};
use exynos_5410_rs::drivers::max77803::{self, Max77803};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// How often a line is printed, µs.
const PERIOD_US: u64 = 5_000_000;

fn pin(name: &str, pin: Pin) {
    println!("  {}: function {} pull {} level {}", name, pin.function(), pin.pull_bits(), pin.read() as u8);
}

fn gauge_registers(gauge: &Max17048) {
    match gauge.registers() {
        Ok(words) => {
            for (i, word) in words.iter().enumerate() {
                println!("  gauge {:#04x}: {:#06x}", 2 + 2 * i, word);
            }
        }
        Err(error) => println!("  gauge registers: {:?}", error),
    }
}

fn charger_registers(chip: &Max77803) {
    match chip.charger_status() {
        Ok(status) => {
            println!(
                "  CHG_INT_OK {:#04x}, DTLS {:02x?}, CNFG_00 {:#04x} 02 {:#04x} 04 {:#04x} 09 {:#04x}",
                status.int_ok, status.details, status.cnfg_00, status.cnfg_02, status.cnfg_04, status.cnfg_09
            );
            println!(
                "  cable {}, wireless {}, VBUS {:?}, {:?}, battery {:?}",
                status.cable(),
                status.wireless(),
                status.vbus(),
                status.state(),
                status.battery()
            );
            println!(
                "  charge current {} mA, input limit {} mA, termination {}",
                status.charge_current_ma(),
                status.input_limit_ma(),
                if status.float_4v35() { "4.35 V" } else { "not 4.35 V" }
            );
        }
        Err(error) => println!("  charger: {:?}", error),
    }
}

fn line(mct: &Mct, gauge: &Max17048, chip: &Max77803) {
    let seconds = mct.micros() / 1_000_000;
    match gauge.read() {
        Ok(reading) => {
            let soc = reading.soc_centipercent();
            let rate = reading.crate_millipercent_per_hour();
            println!(
                "{} s: {} mV, {}.{:02} %, {}{}.{:03} %/h{}",
                seconds,
                reading.millivolts(),
                soc / 100,
                soc % 100,
                if rate < 0 { "-" } else { "" },
                rate.unsigned_abs() / 1000,
                rate.unsigned_abs() % 1000,
                if reading.alert() { ", alert" } else { "" }
            );
        }
        Err(error) => println!("{} s: gauge {:?}", seconds, error),
    }
    match chip.charger_status() {
        Ok(status) => println!(
            "  cable {}, wireless {}, {:?}, battery {:?}",
            status.cable() as u8,
            status.wireless() as u8,
            status.state(),
            status.battery()
        ),
        Err(error) => println!("  charger {:?}", error),
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== battery_test ===");
    mmu::enable();

    println!("as SBOOT left it:");
    let (scl, sda) = max17048::BUS.pins();
    pin("gauge SCL GPK1(4)", scl);
    pin("gauge SDA GPK1(5)", sda);
    pin("gauge alert GPX1(5)", max17048::ALERT);
    let (scl, sda) = max77803::BUS.pins();
    pin("MAX77803 SCL GPK2(0)", scl);
    pin("MAX77803 SDA GPK2(1)", sda);

    let gauge = Max17048::new();
    gauge.init();
    let chip = Max77803::new();
    chip.init();
    println!("gauge version: {:x?}", gauge.version());
    gauge_registers(&gauge);
    println!("charger:");
    charger_registers(&chip);

    println!("Keys: s now, g gauge registers, c charger registers, r restart, d download");
    let uart = console::uart();
    let mut next = mct.micros();
    loop {
        if mct.micros() >= next {
            line(&mct, &gauge, &chip);
            next += PERIOD_US;
        }
        match uart.try_read_byte() {
            Some(b's') => line(&mct, &gauge, &chip),
            Some(b'g') => gauge_registers(&gauge),
            Some(b'c') => charger_registers(&chip),
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
        mct.delay_ms(10);
    }
}
