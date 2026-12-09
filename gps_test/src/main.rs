//! Sets the GPS up ([`Gps`]: a BCM47521 on UART1) and shows what it sends.
//!
//! At start: the pins, UART1's clock and line as SBOOT left them; a loopback test of UART1
//! (its own transmitter into its receiver: clock, divisors and FIFOs without the chip) at each
//! baud rate; [`Gps::init`]; then the chip started and listened to for a while.
//!
//! The chip speaks Broadcom's binary protocol and may say nothing until spoken to: the dump
//! shows whatever comes, in hex and ASCII, with counts, receive errors, CTS and `HOST_WAKE`.
//!
//! Then the start-up `gpsd` does ([`bri`]): autobaud and flow control, the hardware version, the
//! ROM patch (`firmware/gps/47521_A0.bin`, from `tools/gps_patch.py`), out of the ROM; and the
//! frames that come after, decoded ([`frame`]).
//!
//! Keys: `a` the start-up again, `p` power on / off, `r` restart (standby 250 ms, on 250 ms), `b` the next baud rate,
//! `l` listen 3 s, `f` flow control on / off, `k` loopback test, `s` state, `R` restart the
//! phone, `d` download mode. Bytes keep being counted between keys; `l` dumps them.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::gps::bri::{self, Patch};
use exynos_5410_rs::drivers::gps::frame::{self, Found, Header};
use exynos_5410_rs::drivers::gps::link::{self, Link};
use exynos_5410_rs::drivers::gps::search::{self, Event, Satellite};
use exynos_5410_rs::drivers::gps::{self, Gps};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::uart::{Uart, UartId};
use exynos_5410_rs::{BootArgs, console, mmu, print, println};

exynos_5410_rs::entry!(main);

/// The ROM patch, from `firmware/gps/` (empty if it was not there).
static PATCH: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/patch.bin"));
/// gpsd's start-up (`tools/gps_startup.py`), empty if there was none at the build.
static STARTUP: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/startup.bin"));
/// How long [`session`] searches.
const SEARCH_MS: u64 = 30_000;
/// Packets printed after the ROM.
const PACKETS: usize = 12;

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

/// The start-up: restart, flow control, version, patch, out of the ROM, then frames for `ms`.
fn start_up(gps: &Gps, ms: u64) {
    let mct = Mct::new();
    gps.restart();
    match gps.bri_flow_control() {
        Ok(()) => println!("boot ROM: flow control set"),
        Err(error) => {
            println!("boot ROM: flow control: {:x?}", error);
            return;
        }
    }
    match gps.hw_version() {
        Ok(version) => println!(
            "boot ROM: hardware version {:#010x}{}",
            version,
            if version == bri::HW_VERSION_I9500 { " (the GT-I9500's)" } else { "" }
        ),
        Err(error) => {
            println!("boot ROM: version: {:x?}", error);
            return;
        }
    }
    let Some(patch) = Patch::parse(PATCH) else {
        println!("no patch: run tools/gps_patch.py on the stock gpsd, then build again ({} bytes here)", PATCH.len());
        return;
    };
    let begin = mct.micros();
    match gps.load_patch(&patch) {
        Ok(loaded) => println!(
            "patch: {} bytes in {} blocks, {} sent again, {} ms",
            loaded.bytes,
            loaded.blocks,
            loaded.retries,
            (mct.micros() - begin) / 1000
        ),
        Err(error) => {
            println!("patch: {:x?} after {} ms", error, (mct.micros() - begin) / 1000);
            return;
        }
    }
    gps.bri_leave();
    if STARTUP.is_empty() {
        println!("out of the boot ROM; frames for {} ms (no start-up: tools/gps_startup.py):", ms);
        frames(gps, ms);
    } else {
        session(gps, SEARCH_MS);
    }
}

/// What the chip has said in a [`session`], and what the session prints of it.
#[derive(Default)]
struct Seen {
    version: bool,
    capture: Option<[u8; 26]>,
    clock_ms: u32,
    /// A second's batch has come (16.0): time to free and fill slots.
    tick: bool,
    done: [u8; 32],
    done_count: usize,
    started: u32,
    ended: u32,
    /// Ends whose state wasn't "nothing found".
    other_ends: u32,
    other: u32,
    /// The chip reported an assert (19.0): the trace is printed.
    asserted: bool,
    trace: Trace,
}

/// The RPCs both ways with their times, kept for printing after a [`session`].
struct Trace {
    begin: u64,
    count: usize,
    entries: [(u32, u8, u8, u8, u16, [u8; 10]); TRACE],
}

const TRACE: usize = 300;

impl Default for Trace {
    fn default() -> Self {
        Self { begin: Mct::new().micros(), count: 0, entries: [(0, 0, 0, 0, 0, [0; 10]); TRACE] }
    }
}

impl Trace {
    /// `way`: b'>' sent, b'<' received.
    fn note(&mut self, way: u8, payload: &[u8]) {
        let ms = ((Mct::new().micros() - self.begin) / 1000) as u32;
        for rpc in link::rpcs(payload) {
            if self.count < TRACE {
                let mut first = [0u8; 10];
                let n = rpc.args.len().min(10);
                first[..n].copy_from_slice(&rpc.args[..n]);
                self.entries[self.count] = (ms, way, rpc.class, rpc.method, rpc.args.len() as u16, first);
                self.count += 1;
            }
        }
    }

    fn print(&self) {
        for &(ms, way, class, method, length, first) in &self.entries[..self.count] {
            let n = (length as usize).min(10);
            println!("  {:6} {} {}.{} ({}) {:02x?}", ms, way as char, class, method, length, &first[..n]);
        }
    }
}

impl Seen {
    fn take(&mut self, header: &Header) {
        self.trace.note(b'<', header.payload);
        for rpc in link::rpcs(header.payload) {
            let key = (rpc.class, rpc.method);
            if key == search::rpc::VERSION {
                self.version = true;
            } else if key == search::rpc::CAPTURE && rpc.args.len() == 26 && rpc.args[0] == 0 {
                self.capture = rpc.args.try_into().ok();
            } else if key == search::rpc::CLOCK && rpc.args.len() >= 6 {
                self.clock_ms = u32::from_be_bytes([rpc.args[2], rpc.args[3], rpc.args[4], rpc.args[5]]);
                self.tick = true;
            } else if let Some(event) = Event::parse(&rpc) {
                if event.started() {
                    self.started += 1;
                } else {
                    self.ended += 1;
                    if event.state != 0x80 {
                        self.other_ends += 1;
                        println!("  search end {:?} state {:#04x}", Satellite::from_id(event.satellite), event.state);
                    }
                }
            } else if let Some(failed) = search::ChipAssert::parse(&rpc) {
                self.asserted = true;
                println!("  chip assert: {:?}", failed);
            } else if let Some(slots) = search::done_slots(&rpc) {
                for &slot in slots {
                    if self.done_count < self.done.len() {
                        self.done[self.done_count] = slot;
                        self.done_count += 1;
                    }
                }
            } else if !matches!(key, search::rpc::BAND | (16, 1) | (16, 3) | (20, 0) | (20, 1) | (20, 5)) {
                self.other += 1;
                if self.other <= 40 {
                    let shown = rpc.args.len().min(24);
                    println!("  {}.{} ({}): {:02x?}", rpc.class, rpc.method, rpc.args.len(), &rpc.args[..shown]);
                }
            }
        }
    }
}

/// The start-up packets of [`STARTUP`]: (reliable, payload), and the once-a-second payload.
/// `gpsd`'s start-up packets (reliable, bytes) and its periodic payload.
#[allow(clippy::type_complexity)]
fn startup_packets() -> Option<(impl Iterator<Item = (bool, &'static [u8])>, &'static [u8])> {
    let rest = STARTUP.strip_prefix(b"GPSSTART")?;
    let count = u32::from_le_bytes(rest.get(..4)?.try_into().ok()?);
    let mut at = 4;
    let mut packets = [(false, &[][..]); 64];
    for packet in packets.iter_mut().take(count as usize) {
        let flags = *rest.get(at)?;
        let n = u16::from_le_bytes(rest.get(at + 1..at + 3)?.try_into().ok()?) as usize;
        *packet = (flags & 1 != 0, rest.get(at + 3..at + 3 + n)?);
        at += 3 + n;
    }
    let n = u16::from_le_bytes(rest.get(at..at + 2)?.try_into().ok()?) as usize;
    let periodic = rest.get(at + 2..at + 2 + n)?;
    Some((packets.into_iter().take(count as usize), periodic))
}

/// After the boot ROM, as gpsd: its start-up (the chip's RTC capture sent back in 0.9), then a
/// cold search of every GPS PRN and GLONASS channel for `ms`, slots freed and filled each
/// second; prints each second's counts and what isn't known.
fn session(gps: &Gps, ms: u64) {
    let mct = Mct::new();
    let mut link = Link::new();
    let mut seen = Seen::default();
    let Some((packets, periodic)) = startup_packets() else {
        println!("startup.bin doesn't parse");
        return;
    };
    let begin = mct.micros();
    while !seen.version && mct.micros() - begin < 1_000_000 {
        link.poll(gps, &mut |h| seen.take(h));
    }
    println!("out of the boot ROM: version packet {}", if seen.version { "in" } else { "MISSING" });

    // The start-up.
    let mut buffer = [0u8; link::PAYLOAD_MAX];
    for (index, (reliable, payload)) in packets.enumerate() {
        let buffer = &mut buffer[..payload.len()];
        buffer.copy_from_slice(payload);
        // Where 0.9 is, the chip's capture goes.
        let mut at = 0;
        let mut echo = None;
        for rpc in link::rpcs(payload) {
            if (rpc.class, rpc.method) == search::rpc::RTC_ECHO && rpc.args.len() == 26 {
                echo = Some(at + 3);
            }
            at += 3 + rpc.args.len();
        }
        if let Some(at) = echo {
            let wait = mct.micros();
            while seen.capture.is_none() && mct.micros() - wait < 1_000_000 {
                link.poll(gps, &mut |h| seen.take(h));
            }
            let Some(capture) = seen.capture else {
                println!("start-up: no RTC capture (16.3) from the chip to send back");
                return;
            };
            // 0.9 writes the chip's NvRAM record, which 16.3 read: gpsd writes a fresh one (the
            // RTC's time now, by a formula not known); here none, as a chip never used: index
            // and count as read, the words zero.
            buffer[at..at + 2].copy_from_slice(&capture[..2]);
            buffer[at + 2..at + 26].fill(0);
        }
        seen.trace.note(b'>', buffer);
        let sent = if reliable { link.send_reliable(gps, buffer, &mut |h| seen.take(h)) } else { link.send(gps, buffer) };
        if let Err(error) = sent {
            println!("start-up: packet {}: {:?}", index, error);
            return;
        }
    }
    println!(
        "start-up sent in {} ms ({} resent); searching for {} s",
        (mct.micros() - begin) / 1000,
        link.counts.resent,
        ms / 1000
    );

    // The search: every GPS PRN and GLONASS channel in gpsd's order (GPS and GLONASS
    // interleaved, GPS by its plan), the first pass's strategy, then the next's.
    const SLOTS: u8 = 10;
    const GPSD_ORDER: [u8; 46] = [
        0x0a, 0x16, 0x34, 0x1e, 0x1f, 0x35, 0x1d, 0x36, 0x11, 0x37, 0x0f, 0x38, 0x17, 0x39, 0x19, 0x3a, 0x1c, 0x3b,
        0x15, 0x3c, 0x04, 0x3d, 0x14, 0x3e, 0x12, 0x3f, 0x08, 0x40, 0x18, 0x41, 0x13, 0x03, 0x1a, 0x0e, 0x0c, 0x10,
        0x02, 0x01, 0x20, 0x05, 0x07, 0x1b, 0x0d, 0x06, 0x0b, 0x09,
    ];
    let order = |n: usize| -> (Satellite, u8) {
        let id = GPSD_ORDER[n % GPSD_ORDER.len()];
        let pass = (n >= GPSD_ORDER.len()) as usize;
        match Satellite::from_id(id) {
            Some(Satellite::Glonass(k)) => (Satellite::Glonass(k), search::STRATEGY_GLONASS[pass]),
            _ => (Satellite::Gps(id), search::STRATEGY_GPS[pass]),
        }
    };
    let mut next = 0usize;
    let mut fill = [0u8; SLOTS as usize];
    for (slot, entry) in fill.iter_mut().enumerate() {
        *entry = slot as u8;
    }
    let mut to_fill = SLOTS as usize;
    let start = mct.micros();
    let mut seconds = 0;
    seen.tick = false;
    while mct.micros() - start < ms * 1000 {
        link.poll(gps, &mut |h| seen.take(h));
        // As gpsd: the first search right after the start-up, then each second.
        if !seen.tick && seconds > 0 {
            continue;
        }
        seen.tick = false;
        seconds += 1;
        // Free what is done, fill as many slots.
        let mut payload = [0u8; link::PAYLOAD_MAX];
        let mut n = 0;
        for &slot in &seen.done[..seen.done_count] {
            n += link::put_rpc(&mut payload, n, search::rpc::FREE.0, search::rpc::FREE.1, &search::free(slot)).unwrap_or(0);
            if to_fill < fill.len() {
                fill[to_fill] = slot;
                to_fill += 1;
            }
        }
        seen.done_count = 0;
        seen.trace.note(b'>', &payload[..n]);
        if n > 0 && link.send_reliable(gps, &payload[..n], &mut |h| seen.take(h)).is_err() {
            println!("free: no ack");
        }
        n = 0;
        for &slot in &fill[..to_fill] {
            let (satellite, strategy) = order(next);
            next += 1;
            if let Some(args) = search::search(slot, satellite, strategy) {
                n += link::put_rpc(&mut payload, n, search::rpc::SEARCH.0, search::rpc::SEARCH.1, &args).unwrap_or(0);
            }
        }
        to_fill = 0;
        seen.trace.note(b'>', &payload[..n]);
        if n > 0 && link.send_reliable(gps, &payload[..n], &mut |h| seen.take(h)).is_err() {
            println!("search: no ack");
        }
        seen.trace.note(b'>', periodic);
        let _ = link.send(gps, periodic);
        println!(
            "{:3} s: chip {} ms, searches started {} ended {} (other ends {}), next {:?}, other RPCs {}, link {:?}",
            seconds,
            seen.clock_ms,
            seen.started,
            seen.ended,
            seen.other_ends,
            order(next).0,
            seen.other,
            link.counts
        );
    }
    let mut payload = [0u8; 8];
    let n = link::put_rpc(&mut payload, 0, search::rpc::STOP.0, search::rpc::STOP.1, &[]).unwrap_or(0);
    let stopped = link.send_reliable(gps, &payload[..n], &mut |h| seen.take(h));
    println!("stop: {:?}; link {:?}, errors {:#x}", stopped, link.counts, gps.take_errors());
    if seen.asserted {
        println!("trace (ms, way, class.method (length), arguments):");
        seen.trace.print();
    }
}

/// Decodes frames for `ms`; prints the first [`PACKETS`] and counts.
fn frames(gps: &Gps, ms: u64) {
    let mct = Mct::new();
    // SAFETY: the one core here, the one user of BUFFER, and no reference outlives this call.
    let raw = unsafe { &mut *core::ptr::addr_of_mut!(BUFFER) };
    let mut decoder = frame::Decoder::new();
    let (mut packets, mut bad, mut broken, mut total, mut kept) = (0, 0, 0, 0usize, 0usize);
    let mut chunk = [0u8; 64];
    let begin = mct.micros();
    let mut first_us = None;
    while mct.micros() - begin < ms * 1000 {
        let n = gps.read(&mut chunk);
        if n > 0 {
            first_us.get_or_insert(mct.micros() - begin);
        }
        total += n;
        for &byte in &chunk[..n] {
            if kept < CAPTURE {
                raw[kept] = byte;
                kept += 1;
            }
            match decoder.push(byte) {
                Some(Found::Packet(packet)) => {
                    if packets < PACKETS {
                        match Header::parse(packet) {
                            Some(h) => {
                                print!("  seq {:3} flags {:02x} fields {:x?} payload {}:", h.seq, h.flags, h.fields, h.payload.len());
                                for b in h.payload.iter().take(40) {
                                    print!(" {:02x}", b);
                                }
                                println!();
                            }
                            None => println!("  packet {:02x?}", &packet[..packet.len().min(40)]),
                        }
                    }
                    packets += 1;
                }
                Some(Found::BadCrc(_)) => bad += 1,
                Some(Found::Broken) => broken += 1,
                None => {}
            }
        }
    }
    println!(
        "{} bytes, first after {:?} us: {} packets, {} bad CRC, {} broken, {} garbage bytes, errors {:#x}",
        total, first_us, packets, bad, broken, decoder.garbage, gps.take_errors()
    );
    if packets == 0 {
        dump(&raw[..kept.min(DUMP)]);
    }
}

/// In [`bridge`], from the PC: the next byte says what. `ESC 00` the byte `ESC` itself.
const ESC: u8 = 0xA5;
/// After [`ESC`]: the GPS off, on, and the bridge left.
const ESC_LITERAL: u8 = 0;
const ESC_OFF: u8 = 1;
const ESC_ON: u8 = 2;
const ESC_LEAVE: u8 = 3;

/// The console as UART1's other end, so `gpsd` run on a PC (under qemu, on a pty:
/// `tools/gps_bridge.py`) talks to the chip: bytes from the console to the GPS (but [`ESC`]'s),
/// the GPS's back unchanged. The GPS is faster than the console (921600 against 115200 baud):
/// what it sends waits in [`BUFFER`], and when that is full it isn't read, so its flow control
/// holds it.
fn bridge(gps: &Gps) {
    let console = console::uart();
    // SAFETY: the one core here, the one user of BUFFER, and no reference outlives this call.
    let ring = unsafe { &mut *core::ptr::addr_of_mut!(BUFFER) };
    let (mut head, mut tail, mut held) = (0usize, 0usize, 0usize);
    let mut escape = false;
    let mut chunk = [0u8; 64];
    println!("=== bridge ===");
    loop {
        if CAPTURE - held >= chunk.len() {
            let n = gps.read(&mut chunk);
            for &byte in &chunk[..n] {
                ring[head] = byte;
                head = (head + 1) % CAPTURE;
            }
            held += n;
        }
        if held > 0 && console.try_write_byte(ring[tail]) {
            tail = (tail + 1) % CAPTURE;
            held -= 1;
        }
        let Some(byte) = console.try_read_byte() else {
            continue;
        };
        if !escape && byte == ESC {
            escape = true;
            continue;
        }
        if !escape {
            gps.write(&[byte]);
            continue;
        }
        escape = false;
        match byte {
            ESC_LITERAL => gps.write(&[ESC]),
            ESC_OFF => gps.set_power(false),
            ESC_ON => {
                gps.uart().reset_fifos();
                gps.set_power(true);
            }
            ESC_LEAVE => break,
            _ => {}
        }
    }
    let errors = gps.take_errors();
    println!("\n=== bridge left, errors {:#x} ===", errors);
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
    start_up(&gps, LISTEN_MS);

    println!("Keys: a start-up, p power, r restart, b baud, l listen, f flow control, k loopback, s state, B bridge, R restart phone, d download");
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
                start_up(&gps, LISTEN_MS);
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
            b'B' => {
                bridge(&gps);
                pending = 0;
            }
            b'R' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
