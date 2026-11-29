//! Brings the BCM4335 WiFi chip up as far as its backplane, loading no firmware.
//!
//! At start: the pins and channel 1 as SBOOT left them; the chip powered ([`bcm4335::power_on`]);
//! step by step at 1 bit and 400 kHz, the card's start and its CCCR (revisions, capabilities,
//! bus interface, the CIS's manufacturer). Then the chip powered again and started at 1 bit and
//! 12 MHz ([`Bcm4335::start`]): the CCCR read by `CMD52` and by `CMD53`, the slow clock, the ID
//! register, the cores. Then 4 bits at 400 kHz with each of [`VARIANTS`], the chip powered again
//! each time: 4 bits failed with a data CRC error at both rates in the first runs. Each setup
//! also prints what the FIFO got from the failing read and the data lines' idle levels.
//!
//! Keys: `a` again, `o` power off, `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::bcm4335::{self, Bcm4335};
use exynos_5410_rs::drivers::dw_mmc::{self, DwMmc};
use exynos_5410_rs::drivers::gpio::{self, Drive, Pull};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sdio::Sdio;
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// A host and pad setup to try 4 bits with: what the kernel does differently, one at a time.
struct Variant {
    name: &'static str,
    clksel: u32,
    uhs: u32,
    /// Pull-ups on clock, command and GPC1(2), as `exynos_dwmci1_cfg_gpio` sets them.
    pull_ups: bool,
    /// GPD1(1) to function 2, pulled up, as the same function does.
    gpd1: bool,
}

const fn variant(name: &'static str, clksel: u32, uhs: u32, pull_ups: bool, gpd1: bool) -> Variant {
    Variant { name, clksel, uhs, pull_ups, gpd1 }
}

const CLKSEL: u32 = dw_mmc::WIFI_CLKSEL;

/// Tried at 4 bits, 400 kHz.
const VARIANTS: [Variant; 4] = [
    variant("as before", CLKSEL, 0, false, false),
    variant("UHS_REG 1.8 V", CLKSEL, 1, false, false),
    variant("pull-ups", CLKSEL, 0, true, false),
    variant("all three", CLKSEL, 1, true, true),
];

fn apply(v: &Variant) {
    if v.pull_ups {
        for pin in [gpio::GPC1.pin(0), gpio::GPC1.pin(1), gpio::GPC1.pin(2)] {
            pin.set_function(2, Pull::Up);
            pin.set_drive(Drive::X4);
        }
    }
    if v.gpd1 {
        gpio::GPD1.pin(1).set_function(2, Pull::Up);
        gpio::GPD1.pin(1).set_drive(Drive::X4);
    }
}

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

/// The levels of D0-D3 with the bus idle, read as GPIO inputs without and with the pads' pull-ups;
/// the pins go back to the controller after.
fn levels() {
    let data = [gpio::GPC1.pin(3), gpio::GPC1.pin(4), gpio::GPC1.pin(5), gpio::GPC1.pin(6)];
    let mct = Mct::new();
    for (name, pull) in [("no pull", Pull::None), ("pull-up", Pull::Up), ("pull-down", Pull::Down)] {
        for pin in data {
            pin.set_input(pull);
        }
        mct.delay_us(100);
        println!("D0-D3 idle, {}: {:?}", name, data.map(|pin| u8::from(pin.read())));
    }
    for pin in data {
        pin.set_function(2, Pull::None);
    }
}

fn attach(host: DwMmc) {
    println!("--- 1 bit, 12 MHz");
    attach_with(host, false, 12_000_000, true, || {});
    for v in &VARIANTS {
        println!("--- 4 bits, 400 kHz, {}: CLKSEL {:#010x}, UHS_REG {}", v.name, v.clksel, v.uhs);
        attach_with(host.with_clksel(v.clksel).with_uhs(v.uhs), true, 400_000, false, || apply(v));
    }
}

/// One bus setup: start, a `CMD53` of the CCCR (function 0, compared with the `CMD52` reads),
/// the slow clock, the chip ID and, if `scan`, the cores. Returns whether the cores were read.
fn attach_with(host: DwMmc, four_bits: bool, hz: u32, scan: bool, pads: impl Fn()) -> bool {
    bcm4335::power_off();
    Mct::new().delay_ms(50);
    bcm4335::power_on();
    pads();
    let mct = Mct::new();
    let begin = mct.micros();
    let (mut chip, rate) = match Bcm4335::start(host, hz, four_bits) {
        Ok(started) => started,
        Err(error) => {
            println!("Bcm4335::start: {:?}", error);
            return false;
        }
    };
    println!("started at {} Hz, function 1 on, in {} ms", rate, (mct.micros() - begin) / 1000);
    let card = chip.card();
    let mut cccr = [0u8; 8];
    let direct: [Result<u8, _>; 8] = core::array::from_fn(|i| card.read_byte(0, i as u32));
    println!("CCCR by CMD52: {:x?}", direct.map(|r| r.unwrap_or(0xEE)));
    match card.read(0, 0, true, 64, &mut cccr) {
        Ok(()) => println!("CCCR by CMD53: {:x?}", cccr),
        Err(error) => println!("CCCR by CMD53: {:x?}, buffer {:x?}", error, cccr),
    }
    levels();
    match chip.start_slow_clock() {
        Ok(value) => println!("slow clock: control {:#04x}", value),
        Err(error) => {
            println!("slow clock: {:?}", error);
            return false;
        }
    }
    match chip.chip_id() {
        Ok(id) => println!(
            "chip id {:#010x}: chip {:x}, revision {} ({}), package {}, backplane {}",
            id.0,
            id.chip(),
            id.revision(),
            if id.revision() == 0 { "A0" } else { "B0 or later" },
            id.package(),
            id.backplane_type()
        ),
        Err(error) => {
            println!("chip id: {:?}", error);
            return false;
        }
    }
    if !scan {
        return false;
    }
    let begin = mct.micros();
    match chip.scan_cores() {
        Ok(cores) => {
            println!("{} cores in {} ms:", cores.len(), (mct.micros() - begin) / 1000);
            for core in cores {
                println!(
                    "  {:#05x} rev {:2} registers {:#010x} wrapper {:#010x}",
                    core.id, core.revision, core.base, core.wrapper
                );
            }
            true
        }
        Err(error) => {
            println!("cores: {:?}", error);
            false
        }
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
