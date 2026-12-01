//! Brings the WM5102 audio codec up over SPI2 ([`Wm5102`]) and starts its clocks.
//!
//! At start: SPI2, its clock, the codec's pins, `CLKOUT` and the audio power domain as SBOOT
//! left them, then the codec from reset to AIF1 clocking out 48 kHz I2S: [`Wm5102::power_up`],
//! [`Wm5102::boot`], MCLK1 on ([`wm5102::enable_mclk`]), [`Wm5102::start_sysclk`] and
//! [`Wm5102::set_aif1`]. Then the clocks are forced out and I2S0's pins (GPZ, in the audio
//! power domain, switched on for it) are sampled to count BCLK's and LRCLK's edges.
//!
//! Keys: `p` all of that again, `o` power down, `c` MCLK1 off or on and SYSCLK restarted (FLL1
//! should only lock with it on), `k` the clocking registers, `f` the forced AIF1 clocks off or
//! on, `g` samples the pins, `i` ID and revision, `m` dumps registers 0x00-0x1F, `s` the state,
//! `q REG` reads a register and `x REG VALUE` writes one (hex, ended by Enter), `r` restarts,
//! `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::audss;
use exynos_5410_rs::drivers::gpio::{self, Pull};
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::S2mps11;
use exynos_5410_rs::drivers::wm5102::{self, FllConfig, Wm5102};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// The codec's supplies, `vcc_1.8v_ap` (`board-universal5410-pmic-sec.c`).
const LDO_CODEC: u8 = 2;
const RATE: u32 = 48_000;
const BITS: u16 = 16;
/// How long the pins are sampled, ms.
const SAMPLE_MS: u64 = 20;

fn print_state(label: &str, codec: &Wm5102) {
    println!("{}:", label);
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    match pmic.ldo(LDO_CODEC) {
        Ok(ldo) => println!("  LDO{} {:#04x} {:?} {} mV", ldo.number, ldo.raw, ldo.mode, ldo.millivolts),
        Err(error) => println!("  LDO{} read failed: {:?}", LDO_CODEC, error),
    }
    let spi = codec.bus().registers();
    println!(
        "  SPI2 CH_CFG {:#010x} MODE_CFG {:#010x} STATUS {:#010x}; sclk_spi2 source {} ratio {} pre-ratio {} -> bus {} Hz",
        spi.ch_cfg, spi.mode_cfg, spi.status, spi.clock_source, spi.clock_ratio, spi.clock_pre_ratio, spi.bus_hz
    );
    let pins = wm5102::pins();
    println!("  /RESET {:?}  LDOENA {:?}  IRQ {:?}  (function, pull, level)", pins.reset, pins.ldo_enable, pins.irq);
    println!("  PMU_DEBUG (CLKOUT) {:#010x}, MCLK drive {:#010x}", pmu::clkout(), wm5102::mclk_drive());
    println!("  audio power domain {:x?}", audss::power());
}

fn print_clocks(codec: &Wm5102) {
    match codec.clocks() {
        Ok(c) => {
            println!(
                "  32K {:#06x} SYSCLK {:#06x} SR1 {:#06x} SR1 status {:#06x}",
                c.clock_32k, c.system_clock, c.sample_rate_1, c.sample_rate_1_status
            );
            println!("  FLL1 0x171-0x176,0x179 {:04x?}", c.fll1);
            println!("  AIF1 0x500-0x508 {:04x?}", c.aif1);
            println!(
                "  raw status 3 {:#06x} 5 {:#06x}: FLL1 locked {} clock ok {}",
                c.raw_status_3,
                c.raw_status_5,
                c.fll1_locked(),
                c.fll1_clock_ok()
            );
        }
        Err(error) => println!("  read failed: {:?}", error),
    }
}

fn dump(codec: &Wm5102) {
    let mut values = [0u16; 0x20];
    match codec.read_many(0, &mut values) {
        Ok(()) => {
            for (row, chunk) in values.chunks(8).enumerate() {
                println!("  {:#05x}: {:04x?}", row * 8, chunk);
            }
        }
        Err(error) => println!("  read failed: {:?}", error),
    }
}

fn start_sysclk(codec: &Wm5102, mct: &Mct) {
    let begin = mct.micros();
    let result = codec.start_sysclk(RATE);
    println!("start_sysclk({}) in {} us: {:?}", RATE, mct.micros() - begin, result);
}

/// From reset to AIF1 clocking out.
fn bring_up(codec: &Wm5102, mct: &Mct) {
    let begin = mct.micros();
    let result = codec.power_up();
    println!("power_up in {} us: {:?}", mct.micros() - begin, result);
    if result.is_err() {
        return;
    }
    let begin = mct.micros();
    let result = codec.boot();
    println!("boot in {} us: {:?}", mct.micros() - begin, result);
    if result.is_err() {
        return;
    }
    wm5102::enable_mclk(true);
    println!("MCLK1 on: PMU_DEBUG {:#010x}", pmu::clkout());
    start_sysclk(codec, mct);
    println!("set_aif1({}, {}): BCLK {:?} Hz", RATE, BITS, codec.set_aif1(RATE, BITS));
    print_clocks(codec);
}

/// Switches the audio power domain on if it is off, makes GPZ(0-6) inputs and counts each
/// pin's edges over [`SAMPLE_MS`].
fn sample_pins(mct: &Mct) {
    if !audss::power().is_on() {
        println!("audio power domain on: {:x?}", audss::set_power(true));
    }
    if !audss::power().is_on() {
        return;
    }
    for n in 0..7 {
        gpio::GPZ.pin(n).set_input(Pull::None);
    }
    let mut edges = [0u32; 7];
    let mut samples = 0u32;
    let mut last = gpio::GPZ.levels();
    let begin = mct.micros();
    let end = begin + SAMPLE_MS * 1000;
    let mut now = begin;
    while now < end {
        for _ in 0..64 {
            let levels = gpio::GPZ.levels();
            let changed = levels ^ last;
            for (n, count) in edges.iter_mut().enumerate() {
                *count += (changed >> n) & 1;
            }
            last = levels;
        }
        samples += 64;
        now = mct.micros();
    }
    let us = now - begin;
    println!("GPZ over {} us, {} samples ({} per ms):", us, samples, samples as u64 * 1000 / us);
    for (n, &count) in edges.iter().enumerate() {
        // Two edges a period.
        println!("  GPZ({}) {} edges, {} Hz", n, count, count as u64 * 500_000 / us);
    }
}

/// Reads hex numbers separated by spaces up to Enter, echoing; at most `N`.
fn read_hex<const N: usize>(uart: &exynos_5410_rs::drivers::uart::Uart) -> ([u32; N], usize) {
    let mut values = [0u32; N];
    let mut count = 0;
    let mut in_number = false;
    loop {
        let byte = uart.read_byte();
        uart.write_byte(byte);
        let digit = (byte as char).to_digit(16);
        match digit {
            Some(d) if count < N => {
                values[count] = values[count] << 4 | d;
                in_number = true;
            }
            _ => {
                if in_number {
                    count += 1;
                    in_number = false;
                }
                if byte == b'\r' || byte == b'\n' {
                    println!();
                    return (values, count);
                }
            }
        }
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== audio_test ===");
    mmu::enable();

    let expected = FllConfig::new(wm5102::MCLK1_HZ, RATE * 512);
    println!("FLL1 for {} Hz from {} Hz: {:?}", RATE * 512, wm5102::MCLK1_HZ, expected);

    let codec = Wm5102::new();
    print_state("as SBOOT left it", &codec);
    bring_up(&codec, &mct);
    print_state("after bring-up", &codec);
    println!("forced AIF1 clocks: {:?}", codec.force_aif1_clocks(true));
    sample_pins(&mct);

    println!("Keys: p bring-up, o power down, c MCLK1 off/on, k clocks, f forced clocks, g pins, i id,");
    println!("      m dump, s state, r restart, d download");
    let uart = console::uart();
    let mut mclk = true;
    let mut forced = true;
    loop {
        match uart.try_read_byte() {
            Some(b'p') => {
                bring_up(&codec, &mct);
                mclk = true;
                println!("forced AIF1 clocks: {:?}", codec.force_aif1_clocks(forced));
            }
            Some(b'o') => {
                codec.power_down();
                wm5102::enable_mclk(false);
                mclk = false;
                println!("powered down, MCLK1 off");
            }
            Some(b'c') => {
                mclk = !mclk;
                wm5102::enable_mclk(mclk);
                println!("MCLK1 {}: PMU_DEBUG {:#010x}", if mclk { "on" } else { "off" }, pmu::clkout());
                start_sysclk(&codec, &mct);
                print_clocks(&codec);
            }
            Some(b'k') => print_clocks(&codec),
            Some(b'f') => {
                forced = !forced;
                println!("forced AIF1 clocks {}: {:?}", forced, codec.force_aif1_clocks(forced));
            }
            Some(b'g') => sample_pins(&mct),
            Some(b'i') => println!(
                "id {:x?} revision {:x?}",
                codec.read(wm5102::REG_SOFTWARE_RESET),
                codec.read(wm5102::REG_DEVICE_REVISION)
            ),
            Some(b'm') => dump(&codec),
            Some(b'q') => {
                let (values, count) = read_hex::<1>(&uart);
                if count == 1 {
                    println!("{:#x} reads {:x?}", values[0], codec.read(values[0]));
                }
            }
            Some(b'x') => {
                let (values, count) = read_hex::<2>(&uart);
                if count == 2 {
                    let written = codec.write(values[0], values[1] as u16);
                    println!(
                        "{:#x} <- {:#06x} ({:?}), reads {:x?}",
                        values[0],
                        values[1],
                        written,
                        codec.read(values[0])
                    );
                }
            }
            Some(b's') => print_state("now", &codec),
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
        mct.delay_ms(10);
    }
}
