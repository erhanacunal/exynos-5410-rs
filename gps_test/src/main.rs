//! Sets the GPS up ([`Gps`]: a BCM47521 on UART1) and shows what it sends.
//!
//! At start: the pins, UART1's clock and line as SBOOT left them; a loopback test of UART1
//! (its own transmitter into its receiver: clock, divisors and FIFOs without the chip) at each
//! baud rate; [`Gps::init`]; then the chip started and listened to for a while.
//!
//! The chip speaks Broadcom's binary protocol and may say nothing until spoken to: the dump
//! shows whatever comes, in hex and ASCII, with counts, receive errors, CTS and `HOST_WAKE`.
//!
//! `a` speaks to the chip's boot ROM (BRI) as the stock `gpsd` does first
//! (`GlMeSrdAsicinit::Bri_SendAutobaud`, `Bri_RequestHwVersion`): 16 bytes 0x80, then
//! `FF 00 FD 00 00 FC`, sent raw, and listens 1 s.
//!
//! Keys: `a` autobaud and version request, `p` power on / off, `r` restart (standby 250 ms, on 250 ms), `b` the next baud rate,
//! `l` listen 3 s, `f` flow control on / off, `k` loopback test, `s` state, `R` restart the
//! phone, `d` download mode. Bytes keep being counted between keys; `l` dumps them.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::gps::{self, Gps};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::uart::{Uart, UartId};
use exynos_5410_rs::{BootArgs, console, mmu, print, println};

exynos_5410_rs::entry!(main);

/// Rates `glgps` and the chip's ROM may use; 921600 is `gps.xml`'s.
const BAUDS: [u32; 5] = [921_600, 115_200, 230_400, 460_800, 1_500_000];
/// What a listen keeps for its dump.
const CAPTURE: usize = 32 * 1024;
/// What the dump prints of it.
const DUMP: usize = 512;
const LISTEN_MS: u64 = 3000;

static mut BUFFER: [u8; CAPTURE] = [0; CAPTURE];

fn print_state(label: &str) {
    let s = gps::state();
    println!("{}:", label);
    for (name, (function, pull)) in ["RXD", "TXD", "CTS", "RTS"].iter().zip(s.uart_pins) {
        print!("  {} fn {} pull {}", name, function, pull);
    }
    println!();
    println!("  PWR_EN fn {} level {}   HOST_WAKE fn {} level {}", s.pwr_en.0, s.pwr_en.1 as u8, s.host_wake.0, s.host_wake.1 as u8);
    let (source, divider, unmasked, gate) = s.clock;
    println!("  UART1 clock source {} divider {} unmasked {} gate {}", source, divider, unmasked as u8, gate as u8);
    let l = s.line;
    println!(
        "  ULCON {:#x} UCON {:#x} UFCON {:#x} UBRDIV {} UFRACVAL {} UMCON {:#x} UMSTAT {:#x}",
        l.ulcon, l.ucon, l.ufcon, l.ubrdiv, l.ufracval, s.modem.0, s.modem.1
    );
}

/// UART1 into itself at `baud`: 200 bytes out, the same back in order.
fn loopback(uart: Uart, clock_hz: u32, baud: u32) -> bool {
    let Some(actual) = uart.configure(clock_hz, baud, false) else {
        println!("  {} baud: out of reach", baud);
        return false;
    };
    uart.set_loopback(true);
    let mct = Mct::new();
    let mut good = 0;
    let mut wrong = 0;
    let mut expected = 0u8;
    let mut sent = 0u8;
    let begin = mct.micros();
    while good + wrong < 200 && mct.micros() - begin < 100_000 {
        if sent < 200 && uart.try_write_byte(sent.wrapping_mul(37)) {
            sent += 1;
        }
        if let Some(byte) = uart.try_read_byte() {
            if byte == expected.wrapping_mul(37) { good += 1 } else { wrong += 1 }
            expected = expected.wrapping_add(1);
        }
    }
    let errors = uart.take_errors();
    uart.set_loopback(false);
    let ok = good == 200 && wrong == 0 && errors == 0;
    println!("  {} baud (gives {}): {} good, {} wrong, errors {:#x}: {}", baud, actual, good, wrong, errors, if ok { "ok" } else { "FAILED" });
    ok
}

/// Listens for `ms`, keeping what fits, then prints counts and a dump.
fn listen(gps: &Gps, ms: u64, carried: u64) {
    let mct = Mct::new();
    // SAFETY: the one core here, the one user of BUFFER, and no reference outlives this call.
    let buffer = unsafe { &mut *core::ptr::addr_of_mut!(BUFFER) };
    let mut kept = 0;
    let mut total = 0u64;
    let mut errors = 0;
    let mut wakes = 0;
    let mut wake = gps.host_wake();
    let mut cts_seen = (false, false);
    let mut chunk = [0u8; 64];
    let begin = mct.micros();
    let mut first_us = None;
    while mct.micros() - begin < ms * 1000 {
        let n = gps.read(&mut chunk);
        if n > 0 {
            first_us.get_or_insert(mct.micros() - begin);
            let room = (CAPTURE - kept).min(n);
            buffer[kept..kept + room].copy_from_slice(&chunk[..room]);
            kept += room;
            total += n as u64;
        }
        errors |= gps.take_errors();
        let now = gps.host_wake();
        if now != wake {
            wakes += 1;
            wake = now;
        }
        if gps.cts() { cts_seen.0 = true } else { cts_seen.1 = true }
    }
    println!(
        "listened {} ms at {} baud, power {}: {} bytes ({} before), first after {:?} us, errors {:#x}, HOST_WAKE {} changes (now {}), CTS active {} inactive {}",
        ms, gps.baud(), gps.is_powered() as u8, total, carried, first_us, errors, wakes, wake as u8, cts_seen.0 as u8, cts_seen.1 as u8
    );
    dump(&buffer[..kept.min(DUMP)]);
    if kept > 0 {
        let dollars = buffer[..kept].iter().filter(|&&b| b == b'$').count();
        let printable = buffer[..kept].iter().filter(|&&b| (0x20..0x7F).contains(&b) || b == b'\r' || b == b'\n').count();
        println!("  {} '$', {}% printable", dollars, printable * 100 / kept);
    }
}

fn dump(bytes: &[u8]) {
    for (row, line) in bytes.chunks(16).enumerate() {
        print!("  {:04x}:", row * 16);
        for b in line {
            print!(" {:02x}", b);
        }
        for _ in line.len()..16 {
            print!("   ");
        }
        print!("  ");
        for &b in line {
            print!("{}", if (0x20..0x7F).contains(&b) { b as char } else { '.' });
        }
        println!();
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== gps_test ===");
    mmu::enable();

    print_state("as SBOOT left it");
    let uart = Uart::new(UartId::Uart1);
    let clock_hz = uart.clock_from_crystal();
    println!("UART1 loopback from {} Hz:", clock_hz);
    for baud in BAUDS {
        loopback(uart, clock_hz, baud);
    }

    let mut gps = Gps::init();
    print_state("after Gps::init");
    println!("power on, {} ms", gps::POWER_DELAY_MS);
    gps.restart();
    listen(&gps, LISTEN_MS, 0);
    match gps.hw_version(100) {
        Some(version) => println!(
            "boot ROM: hardware version {:#010x}{}",
            version,
            if version == gps::HW_VERSION_I9500 { " (the GT-I9500's)" } else { "" }
        ),
        None => println!("boot ROM: no hardware version"),
    }

    println!("Keys: a autobaud+version, p power, r restart, b baud, l listen, f flow control, k loopback, s state, R restart phone, d download");
    let console = console::uart();
    let mut baud_index = 0;
    let mut flow = true;
    let mut pending = 0u64;
    let mut chunk = [0u8; 64];
    loop {
        pending += gps.read(&mut chunk) as u64;
        let Some(key) = console.try_read_byte() else {
            continue;
        };
        match key {
            b'a' => {
                gps.uart().reset_fifos();
                gps.autobaud();
                mct.delay_ms(5);
                gps.write(&gps::BRI_HW_VERSION);
                println!("sent autobaud and the version request at {} baud", gps.baud());
                listen(&gps, 1000, pending);
                pending = 0;
            }
            b'p' => {
                gps.set_power(!gps.is_powered());
                mct.delay_ms(gps::POWER_DELAY_MS);
                println!("power {}", gps.is_powered() as u8);
            }
            b'r' => {
                gps.restart();
                println!("restarted");
                listen(&gps, LISTEN_MS, 0);
                pending = 0;
            }
            b'b' => {
                baud_index = (baud_index + 1) % BAUDS.len();
                println!("baud {} gives {:?}", BAUDS[baud_index], gps.set_baud(BAUDS[baud_index]));
            }
            b'l' => {
                listen(&gps, LISTEN_MS, pending);
                pending = 0;
            }
            b'f' => {
                flow = !flow;
                gps.uart().set_flow_control(flow);
                println!("flow control {}", flow as u8);
            }
            b'k' => {
                let powered = gps.is_powered();
                for baud in BAUDS {
                    loopback(gps.uart(), clock_hz, baud);
                }
                gps = Gps::init();
                gps.set_power(powered);
                gps.uart().set_flow_control(flow);
                baud_index = 0;
                println!("back at {} baud, power {}", gps.baud(), powered as u8);
            }
            b's' => print_state("now"),
            b'R' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
