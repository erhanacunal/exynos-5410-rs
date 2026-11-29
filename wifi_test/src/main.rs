//! Brings the BCM4335 WiFi chip up as far as its backplane, loading no firmware.
//!
//! At start: the pins and channel 1 as SBOOT left them; the chip powered ([`bcm4335::power_on`]);
//! step by step at 1 bit and 400 kHz, the card's start and its CCCR (revisions, capabilities,
//! bus interface, the CIS's manufacturer). Then the chip powered again and started properly
//! ([`Bcm4335::start`], 4 bits at 12 MHz), its slow clock, its ID register and its cores.
//!
//! Keys: `a` again, `o` power off, `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::bcm4335::{self, Bcm4335};
use exynos_5410_rs::drivers::dw_mmc::DwMmc;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sdio::Sdio;
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// The data rate asked for: the most the crystal gives through the controller.
const DATA_HZ: u32 = 12_000_000;

fn identify(host: DwMmc) {
    println!("power on: BT_EN workaround {}", bcm4335::power_on());
    println!("pins: {:x?}", bcm4335::pin_state());
    if let Err(error) = host.init() {
        println!("host init: {:?}", error);
        return;
    }
    match host.set_clock(bcm4335::IDENTIFY_HZ) {
        Ok(rate) => println!("host: bus {} Hz, card clock {} Hz", host.bus_hz(), rate),
        Err(error) => {
            println!("set_clock: {:?}", error);
            return;
        }
    }
    println!("host: {:x?}", host.state());
    let card = match Sdio::start(host) {
        Ok(card) => card,
        Err(error) => {
            println!("Sdio::start: {:?}", error);
            return;
        }
    };
    println!("card: {:x?}", card);
    println!("CCCR/SDIO revisions {:x?}", card.revisions());
    println!("capabilities {:x?}", card.capabilities());
    println!("bus interface {:x?}", card.bus_interface());
    println!("manufacturer (vendor, device) {:x?}", card.manufacturer());
}

fn attach(host: DwMmc) {
    bcm4335::power_off();
    Mct::new().delay_ms(50);
    bcm4335::power_on();
    let mct = Mct::new();
    let begin = mct.micros();
    let (mut chip, rate) = match Bcm4335::start(host, DATA_HZ) {
        Ok(started) => started,
        Err(error) => {
            println!("Bcm4335::start: {:?}", error);
            return;
        }
    };
    println!(
        "started at {} Hz, 4 bits, function 1 on, in {} ms",
        rate,
        (mct.micros() - begin) / 1000
    );
    match chip.start_slow_clock() {
        Ok(value) => println!("slow clock: control {:#04x}", value),
        Err(error) => {
            println!("slow clock: {:?}", error);
            return;
        }
    }
    match chip.chip_id() {
        Ok(id) => println!(
            "chip id {:#010x}: chip {:x}, revision {} ({}), package {}, backplane {}",
            id.0,
            id.chip(),
            id.revision(),
            if id.revision() == 0 {
                "A0"
            } else {
                "B0 or later"
            },
            id.package(),
            id.backplane_type()
        ),
        Err(error) => {
            println!("chip id: {:?}", error);
            return;
        }
    }
    let begin = mct.micros();
    match chip.scan_cores() {
        Ok(cores) => {
            println!(
                "{} cores in {} ms:",
                cores.len(),
                (mct.micros() - begin) / 1000
            );
            for core in cores {
                println!(
                    "  {:#05x} rev {:2} registers {:#010x} wrapper {:#010x}",
                    core.id, core.revision, core.base, core.wrapper
                );
            }
        }
        Err(error) => println!("cores: {:?}", error),
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== wifi_test ===");
    mmu::enable();

    let host = DwMmc::wifi();
    println!("pins as SBOOT left them: {:x?}", bcm4335::pin_state());
    println!("channel 1 as SBOOT left it: {:x?}", host.state());
    identify(host);
    attach(host);

    println!("Keys: a again, o power off, r restart, d download");
    let uart = console::uart();
    loop {
        match uart.try_read_byte() {
            Some(b'a') => {
                identify(host);
                attach(host);
            }
            Some(b'o') => {
                bcm4335::power_off();
                println!("off: {:x?}", bcm4335::pin_state());
            }
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
