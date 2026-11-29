//! Brings the BCM4335 WiFi chip up as far as its backplane, loading no firmware.
//!
//! At start: the pins and channel 1 as SBOOT left them; the chip powered ([`bcm4335::power_on`]);
//! step by step at 1 bit and 400 kHz, the card's start and its CCCR (revisions, capabilities,
//! bus interface, the CIS's manufacturer). Then the chip powered again and started at 1 bit and
//! 12 MHz ([`Bcm4335::start`]): the CCCR read by `CMD52` and by `CMD53`, the slow clock, the ID
//! register. Then 4 bits at 400 kHz without the channel's other pins ([`bcm4335::OTHER_PINS`]:
//! 4 bits read two bytes late without them in the first runs), with only D4-D7 of them, and 4
//! bits at 12 MHz with all of them, and the cores. Each setup also prints what the FIFO got from the failing read, the data lines' idle levels and a trace
//! of the bus during a `CMD53` ([`trace`]).
//!
//! Keys: `a` again, `o` power off, `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::bcm4335::{self, Bcm4335};
use exynos_5410_rs::drivers::dw_mmc::{DwMmc, Transfer};
use exynos_5410_rs::drivers::gpio::{self, Pull};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sdio::Sdio;
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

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

/// `CMD53` reads of function 0 from address 0, in byte mode, of each length in [`LENGTHS`],
/// each compared with the same bytes read by `CMD52`. At 4 bits an 8-byte block ends before the
/// card's response does; a longer one does not.
fn lengths(card: Sdio) {
    let mut direct = [0u8; 64];
    for (i, byte) in direct.iter_mut().enumerate() {
        *byte = card.read_byte(0, i as u32).unwrap_or(0xEE);
    }
    for length in LENGTHS {
        let mut buffer = [0u8; 64];
        let result = card.read(0, 0, true, 64, &mut buffer[..length]);
        let same = buffer[..length] == direct[..length];
        let late = (1..length).find(|&k| buffer[k..length] == direct[..length - k]);
        println!(
            "CMD53 of {:2} bytes: {:x?}, same as CMD52 {}, late by {:?}, first {:x?}",
            length,
            result.err(),
            same,
            if same { None } else { late },
            &buffer[..8]
        );
    }
}

/// Function 0 takes at most its block size in byte mode: 64 timed out at both bus widths.
const LENGTHS: [usize; 5] = [4, 8, 12, 16, 32];

/// GPC1 samples kept by [`trace`].
const SAMPLES: usize = 16 * 1024;

/// A `CMD53` reading the CCCR's first 8 bytes (function 0, byte mode), with GPC1 sampled as fast
/// as the CPU reads it meanwhile; prints at each rising clock edge (pin 0) the command line
/// (pin 1) and the data lines as a hex digit (D3..D0, pins 6..3), and the cycles before the first
/// edge. Only means something if the `DAT` register shows the pads while on function 2.
fn trace(host: DwMmc) {
    let transfer = Transfer { index: 53, argument: (1 << 26) | 8, block_size: 8, multiple: false };
    let mut samples = [0u8; SAMPLES];
    let mct = Mct::new();
    if let Err(error) = host.begin_read(transfer, 8) {
        println!("trace: {:?}", error);
        return;
    }
    let begin = mct.micros();
    for sample in samples.iter_mut() {
        *sample = gpio::GPC1.levels() as u8;
    }
    let us = mct.micros() - begin;
    let (status, response) = host.end_read();
    let changes = samples.windows(2).filter(|w| w[0] != w[1]).count();
    println!(
        "trace: {} samples in {} us, {} changes, status {:#x}, response {:#010x}",
        SAMPLES, us, changes, status, response
    );
    let mut cmd = [b' '; 400];
    let mut data = [b' '; 400];
    let mut edges = 0;
    for w in samples.windows(2) {
        if w[0] & 1 == 0 && w[1] & 1 == 1 && edges < cmd.len() {
            cmd[edges] = if w[1] & 2 != 0 { b'1' } else { b'0' };
            data[edges] = b"0123456789abcdef"[usize::from((w[1] >> 3) & 0xF)];
            edges += 1;
        }
    }
    println!("{} rising clock edges", edges);
    for start in (0..edges).step_by(100) {
        let end = (start + 100).min(edges);
        println!("cmd  {:4}: {}", start, core::str::from_utf8(&cmd[start..end]).unwrap_or("?"));
        println!("data {:4}: {}", start, core::str::from_utf8(&data[start..end]).unwrap_or("?"));
    }
}

/// Puts GPC1(2) and GPD1(1) back to inputs, leaving of [`bcm4335::OTHER_PINS`] only D4-D7 on
/// function 2: which of them 4 bits needs.
fn only_d4_d7() {
    for pin in [gpio::GPC1.pin(2), gpio::GPD1.pin(1)] {
        pin.set_input(Pull::None);
    }
}

/// D4-D7 back to inputs too, as SBOOT leaves them: 4 bits should fail again.
fn none_of_them() {
    for pin in bcm4335::OTHER_PINS {
        pin.set_input(Pull::None);
    }
}

fn attach(host: DwMmc) {
    println!("--- 1 bit, 12 MHz");
    attach_with(host, false, 12_000_000, false, || {});
    println!("--- 4 bits, 400 kHz, the other pins as inputs, as SBOOT leaves them");
    attach_with(host, true, 400_000, false, none_of_them);
    println!("--- 4 bits, 400 kHz, only D4-D7 on function 2");
    attach_with(host, true, 400_000, false, only_d4_d7);
    println!("--- 4 bits, 12 MHz, all the other pins as the kernel sets them");
    attach_with(host, true, 12_000_000, true, || {});
}

/// One bus setup: start, a `CMD53` of the CCCR (function 0, compared with the `CMD52` reads),
/// the slow clock, the chip ID and, if `scan`, the cores. Returns whether all of it read.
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
    lengths(card);
    levels();
    if hz <= 400_000 && cccr[0] != 0x43 {
        trace(host);
    }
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
        return true;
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
