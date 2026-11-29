//! Brings the BCM4335 WiFi chip up and runs its firmware.
//!
//! At start ([`firmware`]): the chip powered, its card at 4 bits and 12 MHz, attached (the
//! Cortex-R4 halted, the RAM size), the firmware and NVRAM built in from `firmware/wifi/`
//! written to its RAM and read back, the firmware started, and after [`WATCH_MS`] its console
//! log; then the first commands over function 2 ([`query`]): the command interface's version,
//! `ver`, the MAC address and the CIS, with the module it names; then a scan ([`scan`]), and
//! joining the network named in `firmware/wifi/network.txt` with WPA2 ([`join`]). Key `a` runs the bus tests of
//! the earlier runs, described below.
//!
//! Bus tests: the pins and channel 1 as SBOOT left them; the chip powered ([`bcm4335::power_on`]);
//! step by step at 1 bit and 400 kHz, the card's start and its CCCR (revisions, capabilities,
//! bus interface, the CIS's manufacturer). Then the chip powered again and started at 1 bit and
//! 12 MHz ([`Bcm4335::start`]): the CCCR read by `CMD52` and by `CMD53`, the slow clock, the ID
//! register. Then 4 bits at 400 kHz without the channel's other pins ([`bcm4335::OTHER_PINS`]:
//! 4 bits read two bytes late without them in the first runs), with only D4-D7 of them, and 4
//! bits at 12 MHz with all of them, and the cores. Each setup also prints what the FIFO got from the failing read, the data lines' idle levels and a trace
//! of the bus during a `CMD53` ([`trace`]).
//!
//! Keys: `f` the firmware again, `q` the queries, `s` a scan, `j` join again, `c` the console, `m` the mailbox, `a` the bus tests, `o` power
//! off, `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::bcm4335::{self, Activity, Bcm4335};
use exynos_5410_rs::wpa::Supplicant;
use exynos_5410_rs::drivers::dw_mmc::{DwMmc, Transfer};
use exynos_5410_rs::drivers::gpio::{self, Pull};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sdio::Sdio;
use exynos_5410_rs::{BootArgs, console, crypto, mmu, println};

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

/// The B0 chip's firmware and NVRAM, from `firmware/wifi/` at build time (see `build.rs`).
static FIRMWARE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bcmdhd_sta.bin"));
static NVRAM: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/nvram_net.txt"));
/// The network to join: its name and passphrase on two lines, not committed.
static NETWORK: &str = include_str!(concat!(env!("OUT_DIR"), "/network.txt"));

/// How long [`firmware`] waits after starting the firmware before reading its console, ms.
const WATCH_MS: u64 = 2000;

/// Prints the firmware's shared structure and console log, as text.
fn show_console(chip: &mut Bcm4335) {
    match chip.shared() {
        Ok(Some(shared)) => {
            println!("shared: {:x?}", shared);
            let mut log = [0u8; bcm4335::CONSOLE_MAX];
            match chip.console(&shared, &mut log) {
                Ok((length, index)) => {
                    println!("console, write index {}, last {} bytes:", index, length);
                    for line in log[..length].split(|&b| b == b'\n') {
                        let text = line.strip_suffix(b"\r").unwrap_or(line);
                        if text.iter().all(|&b| b == 0) {
                            continue;
                        }
                        let printable = text.iter().all(|&b| (0x20..0x7F).contains(&b) || b == b'\t');
                        match core::str::from_utf8(text) {
                            Ok(text) if printable => println!("  | {}", text),
                            _ => println!("  | {:x?}", text),
                        }
                    }
                }
                Err(error) => println!("console: {:?}", error),
            }
        }
        Ok(None) => println!("shared: not yet, last RAM word and token {:x?}", chip.last_ram_word()),
        Err(error) => println!("shared: {:?}", error),
    }
}

/// The text up to its first zero, if it is printable.
fn text(bytes: &[u8]) -> &str {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    let text = bytes[..end].strip_suffix(b"\n").unwrap_or(&bytes[..end]);
    match core::str::from_utf8(text) {
        Ok(text) if text.bytes().all(|b| (0x20..0x7F).contains(&b)) => text,
        _ => "?",
    }
}

/// The firmware's first commands over function 2: its command interface version, `ver`, the
/// MAC address, the CIS and the module it names; then the events it sent meanwhile.
fn query(chip: &mut Bcm4335) {
    let mct = Mct::new();
    let begin = mct.micros();
    match chip.ioctl_version() {
        Ok(version) => println!("WLC_GET_VERSION: {} ({} us)", version, mct.micros() - begin),
        Err(error) => {
            println!("WLC_GET_VERSION: {:?}", error);
            println!("mailbox (int status, data): {:x?}", chip.mailbox());
            return;
        }
    }
    match chip.version_text() {
        Ok(version) => println!("ver: {}", text(&version)),
        Err(error) => println!("ver: {:?}", error),
    }
    match chip.mac_address() {
        Ok(mac) => println!(
            "cur_etheraddr: {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
        ),
        Err(error) => println!("cur_etheraddr: {:?}", error),
    }
    match chip.cis() {
        Ok(cis) => {
            let used = cis.iter().rposition(|&b| b != 0 && b != 0xFF).map_or(0, |i| i + 1);
            println!("cisdump: {} bytes up to the last that is not 0 or ff", used);
            for (i, row) in cis[..used.next_multiple_of(32).min(cis.len())].chunks(32).enumerate() {
                println!("  {:03x}: {:02x?}", i * 32, row);
            }
            let vendor = bcm4335::cis_vendor(&cis);
            let module = bcm4335::module_name(vendor);
            let file = if module == "semco" { "nvram_net.txt" } else { "nvram_net.txt_<module>" };
            println!("vendor tuple (length, id): {:02x?}: module {}, NVRAM {}", vendor, module, file);
        }
        Err(error) => {
            println!("cisdump: {:?}", error);
            match chip.otp("otpdump") {
                Ok(otp) => {
                    let used = otp.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
                    println!("otpdump: {} bytes up to the last that is not 0", used);
                    for (i, row) in otp[..used.next_multiple_of(32).min(otp.len())].chunks(32).enumerate() {
                        println!("  {:03x}: {:02x?}", i * 32, row);
                    }
                }
                Err(error) => println!("otpdump: {:?}", error),
            }
        }
    }
    let mut events = 0;
    while let Ok(Some(event)) = chip.next_event() {
        println!("event: {:x?}", event);
        events += 1;
        if events == 16 {
            break;
        }
    }
    println!("frames read so far: {}", chip.frames_read());
}

/// How long a scan of all channels may take.
const SCAN_TIMEOUT_MS: u64 = 15_000;
/// Networks listed by one scan, each access point once.
const MAX_NETWORKS: usize = 48;

/// Readies the radio and scans all channels, listing each access point once, with the
/// strongest signal seen.
fn scan(chip: &mut Bcm4335) -> Option<Target> {
    let mct = Mct::new();
    let begin = mct.micros();
    if let Err(error) = chip.prepare_radio() {
        println!("prepare_radio: {:?}", error);
        return None;
    }
    let wanted = network().map(|(ssid, _)| ssid.as_bytes());
    let mut target: Option<Target> = None;
    println!("radio ready in {} ms", (mct.micros() - begin) / 1000);
    let mut seen = [None::<bcm4335::Bss>; MAX_NETWORKS];
    let mut results = 0u32;
    let begin = mct.micros();
    let status = chip.scan(SCAN_TIMEOUT_MS, |bss, rsn| {
        results += 1;
        let named = Some(&bss.ssid[..usize::from(bss.ssid_length)]) == wanted;
        if named && rsn.len() <= RSN_MAX && target.is_none_or(|t| bss.rssi > t.bss.rssi) {
            let mut copy = [0; RSN_MAX];
            copy[..rsn.len()].copy_from_slice(rsn);
            target = Some(Target { bss: *bss, rsn: copy, rsn_length: rsn.len() });
        }
        match seen.iter_mut().find(|slot| slot.is_none_or(|s| s.bssid == bss.bssid)) {
            Some(slot @ None) => *slot = Some(*bss),
            Some(Some(old)) if bss.rssi > old.rssi => *old = *bss,
            _ => {}
        }
    });
    let ms = (mct.micros() - begin) / 1000;
    println!("scan: {:?} after {} ms, {} results", status, ms, results);
    for bss in seen.iter().flatten() {
        let b = bss.bssid;
        println!(
            "  {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} ch {:3} {:4} dBm {:?} \"{}\"",
            b[0], b[1], b[2], b[3], b[4], b[5], bss.channel, bss.rssi, bss.security,
            text(&bss.ssid[..usize::from(bss.ssid_length)])
        );
    }
    let mut events = 0;
    while let Ok(Some(event)) = chip.next_event() {
        println!("event: {:x?}", event);
        events += 1;
        if events == 16 {
            break;
        }
    }
    target
}

/// The network to join, from `firmware/wifi/network.txt`: its name and passphrase.
fn network() -> Option<(&'static str, &'static str)> {
    let mut lines = NETWORK.lines().map(str::trim);
    let ssid = lines.next().filter(|s| !s.is_empty())?;
    let passphrase = lines.next().filter(|s| (8..=63).contains(&s.len()))?;
    Some((ssid, passphrase))
}

/// Bytes of the security element kept from a scan.
const RSN_MAX: usize = 64;
/// How long joining and the handshake may take.
const JOIN_TIMEOUT_MS: u64 = 10_000;
/// How long the connection is watched after joining.
const WATCH_LINK_MS: u64 = 10_000;

/// The access point to join, the strongest of the network's in the scan, with its RSN element.
#[derive(Clone, Copy)]
struct Target {
    bss: bcm4335::Bss,
    rsn: [u8; RSN_MAX],
    rsn_length: usize,
}

/// How often a DHCP DISCOVER goes out while the connection is watched.
const DISCOVER_EVERY_MS: u64 = 3000;
/// Bytes of the DISCOVER: Ethernet, IPv4, UDP, BOOTP's fixed part, the magic cookie, options.
const DISCOVER_BYTES: usize = 14 + 20 + 8 + 236 + 4 + 9;

/// The ones' complement sum of RFC 791, over 16-bit words.
fn ip_checksum(bytes: &[u8]) -> u16 {
    let mut sum: u32 = bytes.chunks(2).map(|c| u32::from(u16::from_be_bytes([c[0], *c.get(1).unwrap_or(&0)]))).sum();
    while sum > 0xFFFF {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

/// A DHCP DISCOVER (RFC 2131), broadcast, asking for the answer to be broadcast too: from
/// 0.0.0.0:68 to 255.255.255.255:67, without a UDP checksum (allowed for IPv4).
fn dhcp_discover(own: [u8; 6], xid: u32) -> [u8; DISCOVER_BYTES] {
    let mut f = [0u8; DISCOVER_BYTES];
    f[0..6].fill(0xFF);
    f[6..12].copy_from_slice(&own);
    f[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
    let ip = &mut f[14..34];
    ip[0] = 0x45;
    ip[2..4].copy_from_slice(&((DISCOVER_BYTES - 14) as u16).to_be_bytes());
    ip[8] = 64;
    ip[9] = 17;
    ip[16..20].fill(0xFF);
    let checksum = ip_checksum(ip);
    ip[10..12].copy_from_slice(&checksum.to_be_bytes());
    let udp = &mut f[34..42];
    udp[0..2].copy_from_slice(&68u16.to_be_bytes());
    udp[2..4].copy_from_slice(&67u16.to_be_bytes());
    udp[4..6].copy_from_slice(&((DISCOVER_BYTES - 34) as u16).to_be_bytes());
    let bootp = &mut f[42..];
    bootp[0] = 1;
    bootp[1] = 1;
    bootp[2] = 6;
    bootp[4..8].copy_from_slice(&xid.to_be_bytes());
    bootp[10..12].copy_from_slice(&0x8000u16.to_be_bytes());
    bootp[28..34].copy_from_slice(&own);
    bootp[236..240].copy_from_slice(&[0x63, 0x82, 0x53, 0x63]);
    bootp[240..248].copy_from_slice(&[53, 1, 1, 55, 3, 1, 3, 6]);
    // The end option: the last byte.
    f[DISCOVER_BYTES - 1] = 255;
    f
}

/// If `frame` is a DHCP answer to `xid`: its message type, the address offered, and the
/// server's (option 54).
fn dhcp_answer(frame: &[u8], xid: u32) -> Option<(u8, [u8; 4], [u8; 4])> {
    if frame.len() < 42 + 240 || frame[12..14] != [0x08, 0x00] || frame[23] != 17 {
        return None;
    }
    let ihl = usize::from(frame[14] & 0xF) * 4;
    let udp = frame.get(14 + ihl..)?;
    if udp.len() < 8 + 240 || udp[0..4] != [0, 67, 0, 68] {
        return None;
    }
    let bootp = &udp[8..];
    if bootp[0] != 2 || bootp[4..8] != xid.to_be_bytes() {
        return None;
    }
    let offered = [bootp[16], bootp[17], bootp[18], bootp[19]];
    let (mut kind, mut server) = (0, [0; 4]);
    let mut options = &bootp[240..];
    while let [code, rest @ ..] = options {
        match *code {
            0 => options = rest,
            255 => break,
            _ => {
                let [length, rest @ ..] = rest else { break };
                let Some(value) = rest.get(..usize::from(*length)) else { break };
                match (*code, value) {
                    (53, [k]) => kind = *k,
                    (54, [a, b, c, d]) => server = [*a, *b, *c, *d],
                    _ => {}
                }
                options = &rest[usize::from(*length)..];
            }
        }
    }
    Some((kind, offered, server))
}

fn report(activity: Activity) {
    let mct = Mct::new();
    println!("  {:>8} us {:x?}", mct.micros(), activity);
}

/// Joins the network the scan found, runs the WPA2 handshake on this side, then watches the
/// connection: each frame that arrives (decrypted by the chip with the keys handed over).
fn join(chip: &mut Bcm4335, target: Option<Target>) {
    let Some((ssid, passphrase)) = network() else {
        println!("no network: put its name and passphrase on two lines in firmware/wifi/network.txt");
        return;
    };
    let Some(target) = target else {
        println!("\"{}\" was not in the scan", ssid);
        return;
    };
    let mct = Mct::new();
    println!("crypto self-test: {}", if crypto::self_test() { "pass" } else { "FAIL" });
    let begin = mct.micros();
    let key = crypto::wpa_key(passphrase.as_bytes(), ssid.as_bytes());
    println!("key from the passphrase in {} ms", (mct.micros() - begin) / 1000);
    let own = match chip.mac_address() {
        Ok(mac) => mac,
        Err(error) => {
            println!("cur_etheraddr: {:?}", error);
            return;
        }
    };
    // The nonce from what varies between runs: the time, the scan, the chip's frame count.
    let pool = crypto::Hmac::new(&own).sign(&[
        &mct.micros().to_le_bytes(),
        &target.bss.rssi.to_le_bytes(),
        &target.rsn[..target.rsn_length],
        &chip.frames_read().to_le_bytes(),
    ]);
    let mut nonce = [0; 32];
    crypto::prf(&pool, b"Init Counter", &mct.micros().to_le_bytes(), &mut nonce);
    let rsn = &target.rsn[..target.rsn_length];
    let Some(mut supplicant) = Supplicant::new(key, own, target.bss.bssid, rsn, nonce) else {
        println!("the access point asks for what this cannot do: RSN {:02x?}", rsn);
        return;
    };
    let b = target.bss.bssid;
    println!(
        "joining \"{}\" at {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}, channel {}, {} dBm",
        ssid, b[0], b[1], b[2], b[3], b[4], b[5], target.bss.channel, target.bss.rssi
    );
    let begin = mct.micros();
    if let Err(error) = chip.connect(ssid.as_bytes(), &mut supplicant, JOIN_TIMEOUT_MS, report) {
        println!("connect: {:?} after {} ms", error, (mct.micros() - begin) / 1000);
        return;
    }
    println!("connected in {} ms: keys installed", (mct.micros() - begin) / 1000);

    let mut buffer = [0u8; 2048];
    let (mut frames, mut bytes) = (0u32, 0usize);
    let mut types = [(0u16, 0u32); 8];
    let read_before = chip.frames_read();
    let xid = u32::from_le_bytes([nonce[0], nonce[1], nonce[2], nonce[3]]);
    let (mut sent, mut last_sent) = (0u32, None::<u64>);
    let begin = mct.micros();
    while mct.micros() - begin < WATCH_LINK_MS * 1000 {
        let now = mct.micros();
        if last_sent.is_none_or(|t| now - t >= DISCOVER_EVERY_MS * 1000) {
            last_sent = Some(now);
            match chip.send_ethernet(&dhcp_discover(own, xid)) {
                Ok(()) => sent += 1,
                Err(error) => println!("send DISCOVER: {:?}", error),
            }
        }
        match chip.poll(&mut supplicant, &mut buffer, report) {
            Ok(Some(length)) => {
                frames += 1;
                bytes += length;
                let ethertype = u16::from_be_bytes([buffer[12], buffer[13]]);
                if let Some(slot) = types.iter_mut().find(|(t, n)| *t == ethertype || *n == 0) {
                    *slot = (ethertype, slot.1 + 1);
                }
                if let Some((kind, offered, server)) = dhcp_answer(&buffer[..length], xid) {
                    println!(
                        "  {:>8} us DHCP type {} (2 offer): {}.{}.{}.{} offered by {}.{}.{}.{}",
                        mct.micros(), kind, offered[0], offered[1], offered[2], offered[3],
                        server[0], server[1], server[2], server[3]
                    );
                }
            }
            Ok(None) => {}
            Err(error) => {
                println!("poll: {:?}", error);
                break;
            }
        }
    }
    println!(
        "in {} s: {} DISCOVERs sent; {} frames read from the chip, {} Ethernet frames, {} bytes; by Ethernet type:",
        WATCH_LINK_MS / 1000,
        sent,
        chip.frames_read() - read_before,
        frames,
        bytes
    );
    for (ethertype, count) in types.iter().filter(|(_, n)| *n != 0) {
        println!("  {:04x}: {}", ethertype, count);
    }
}

/// Powers the chip, starts the card at 4 bits and 12 MHz, attaches, loads the firmware and
/// NVRAM, starts it and reads its console. Returns the chip, to look at again.
fn firmware(host: DwMmc) -> Option<Bcm4335> {
    if FIRMWARE.is_empty() || NVRAM.is_empty() {
        println!(
            "firmware {} bytes, NVRAM {} bytes: put bcmdhd_sta.bin and nvram_net.txt in firmware/wifi/ and build again",
            FIRMWARE.len(),
            NVRAM.len()
        );
        return None;
    }
    println!(
        "firmware {} bytes (crc32 {:08x}), NVRAM text {} bytes",
        FIRMWARE.len(),
        exynos_5410_rs::crc32::crc32(FIRMWARE),
        NVRAM.len()
    );
    bcm4335::power_off();
    Mct::new().delay_ms(50);
    bcm4335::power_on();
    let mct = Mct::new();
    let (mut chip, rate) = match Bcm4335::start(host, 12_000_000, true) {
        Ok(started) => started,
        Err(error) => {
            println!("Bcm4335::start: {:?}", error);
            return None;
        }
    };
    println!("card at {} Hz, 4 bits", rate);
    match chip.attach() {
        Ok(id) => println!(
            "attached: chip id {:#010x}, RAM {} KiB at {:#x}, PMU revision {}",
            id.0,
            chip.ram_size() / 1024,
            bcm4335::RAM_BASE,
            chip.pmu_revision()
        ),
        Err(error) => {
            println!("attach: {:?}", error);
            return None;
        }
    }
    match chip.load_firmware(FIRMWARE, NVRAM) {
        Ok(info) => println!(
            "loaded: {:x?}; writing {} KiB/s, reading back {} KiB/s",
            info,
            info.code_bytes as u64 * 1_000_000 / 1024 / info.write_us.max(1),
            info.code_bytes as u64 * 1_000_000 / 1024 / info.verify_us.max(1)
        ),
        Err(error) => {
            println!("load: {:?}", error);
            return Some(chip);
        }
    }
    println!("last RAM word and token before start: {:x?}", chip.last_ram_word());
    let begin = mct.micros();
    match chip.start_firmware() {
        Ok((clock, ready_ms)) => {
            println!("started: clock control {:#04x}, function 2 ready after {} ms", clock, ready_ms)
        }
        Err(error) => {
            println!("start: {:?}, after {} ms", error, (mct.micros() - begin) / 1000);
            println!("mailbox (int status, data): {:x?}", chip.mailbox());
            show_console(&mut chip);
            return Some(chip);
        }
    }
    println!("mailbox (int status, data): {:x?}", chip.mailbox());
    mct.delay_ms(WATCH_MS);
    show_console(&mut chip);
    query(&mut chip);
    let target = scan(&mut chip);
    join(&mut chip, target);
    Some(chip)
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== wifi_test ===");
    mmu::enable();

    let host = DwMmc::wifi();
    println!("pins as SBOOT left them: {:x?}", bcm4335::pin_state());
    println!("channel 1 as SBOOT left it: {:x?}", host.state());
    let mut chip = firmware(host);

    println!("Keys: f firmware again, q queries, s scan, j join, c console, m mailbox, a bus tests, o power off, r restart, d download");
    let uart = console::uart();
    loop {
        match uart.try_read_byte() {
            Some(b'f') => chip = firmware(host),
            Some(b'c') => match chip.as_mut() {
                Some(chip) => show_console(chip),
                None => println!("no chip"),
            },
            Some(b's') => match chip.as_mut() {
                Some(chip) => {
                    scan(chip);
                }
                None => println!("no chip"),
            },
            Some(b'j') => match chip.as_mut() {
                Some(chip) => {
                    let _ = chip.disassociate();
                    let target = scan(chip);
                    join(chip, target);
                }
                None => println!("no chip"),
            },
            Some(b'q') => match chip.as_mut() {
                Some(chip) => query(chip),
                None => println!("no chip"),
            },
            Some(b'm') => match chip.as_mut() {
                Some(chip) => println!("mailbox (int status, data): {:x?}", chip.mailbox()),
                None => println!("no chip"),
            },
            Some(b'a') => {
                chip = None;
                identify(host);
                attach(host);
            }
            Some(b'o') => {
                chip = None;
                bcm4335::power_off();
                println!("off: {:x?}", bcm4335::pin_state());
            }
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
