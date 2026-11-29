//! Images over WiFi: the chip brought up as in `wifi_test` (its firmware built in, SDIO at
//! 50 MHz), the network of `firmware/wifi/network.txt` joined with WPA2, `smoltcp` with DHCP,
//! and an HTTP server on port 80, polled together with the UART protocol of [`crate`].
//!
//! # HTTP
//!
//! | Request | Does |
//! |---|---|
//! | `GET /` | a page saying what is here |
//! | `POST /boot` (or `PUT`) | runs the body from RAM, like `EXYNBOOT` |
//!
//! The body is a `.bin`, or a `boot.img` whose kernel is then taken. It needs a
//! `Content-Length`; `Expect: 100-continue` is answered. An `X-CRC32` header (8 hex digits, the
//! CRC-32 of the body as sent) is checked when present: TCP's own checksums are weak, and
//! `tools/httpboot.py` always sends it. The answer comes once the image is checked, then the
//! connection closes and the image starts:
//!
//! ```text
//! curl --data-binary @target/armv7a-none-eabihf/release/hello_world.bin http://<address>/boot
//! ```
//!
//! The address comes by DHCP and is printed; the name [`HOSTNAME`] goes with the request, which
//! many routers then resolve. Saving to the eMMC (the 4412 crate's `/save`, `/flash`,
//! `/system/…`) waits for the eMMC's filesystem.
//!
//! # State
//!
//! The MMU and caches are on while this runs; [`crate::start`] turns them off before the jump.
//! No interrupts: everything is polled.

use exynos_5410_rs::drivers::bcm4335::{self, Activity, Bcm4335, Bss, Error};
use exynos_5410_rs::drivers::dw_mmc::DwMmc;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::wifi_device::WifiDevice;
use exynos_5410_rs::wpa::Supplicant;
use exynos_5410_rs::{console, crypto, println};
use smoltcp::iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage};
use smoltcp::socket::{dhcpv4, tcp};
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{DhcpOption, EthernetAddress, HardwareAddress, IpCidr};

use crate::{MAX_LEN, crc};

static FIRMWARE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bcmdhd_sta.bin"));
static NVRAM: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/nvram_net.txt"));
static NETWORK: &str = include_str!(concat!(env!("OUT_DIR"), "/network.txt"));

/// The name given to DHCP (option 12).
pub const HOSTNAME: &str = "exynos5410";
/// The card clocks tried, with whether each needs EPLL: as `wifi_test`.
const RATES: [(u32, bool); 2] = [(50_000_000, true), (12_000_000, false)];
const EPLL_INTO_HOST_HZ: u32 = 100_000_000;
const SCAN_TIMEOUT_MS: u64 = 15_000;
const JOIN_TIMEOUT_MS: u64 = 10_000;
const DHCP_TIMEOUT_MS: u64 = 15_000;
const RSN_MAX: usize = 64;

const HTTP_PORT: u16 = 80;
/// Room for a body in flight: the window offered to the sender.
const SERVER_RX: usize = 32 * 1024;
const SERVER_TX: usize = 2 * 1024;
const REQUEST_MAX: usize = 1024;
/// A quiet peer is given up after this.
const TCP_TIMEOUT: Duration = Duration::from_secs(10);
/// How long the answer gets to leave before the image starts.
const ANSWER_LINGER_MS: u64 = 1000;
const ANDROID_MAGIC: &[u8; 8] = b"ANDROID!";
const CONTINUE: &[u8] = b"HTTP/1.1 100 Continue\r\n\r\n";
const SOCKETS: usize = 2;
/// Bad frames whose history is printed; the count is still printed with each upload.
const BAD_FRAMES_SHOWN: u32 = 2;

const USAGE: &[u8] = b"uart_boot on the Exynos 5410 (Galaxy S4 GT-I9500)\n\
POST (or PUT) a .bin, or a boot.img, to /boot to run it from RAM.\n\
Optional header X-CRC32: <8 hex digits>, the CRC-32 of the body.\n\
curl --data-binary @app.bin http://<this address>/boot\n";

/// Whether WiFi is built in: the firmware, the NVRAM and a network to join.
pub fn configured() -> bool {
    !FIRMWARE.is_empty() && !NVRAM.is_empty() && network().is_some()
}

fn network() -> Option<(&'static str, &'static str)> {
    let mut lines = NETWORK.lines().map(str::trim);
    let ssid = lines.next().filter(|s| !s.is_empty())?;
    let passphrase = lines.next().filter(|s| (8..=63).contains(&s.len()))?;
    Some((ssid, passphrase))
}

fn now() -> Instant {
    Instant::from_micros(Mct::new().micros() as i64)
}

fn ms_since(begin: u64) -> u64 {
    (Mct::new().micros() - begin) / 1000
}

fn report(activity: Activity) {
    if let Activity::Event(_) = activity {
        return;
    }
    println!("uart_boot: WiFi {:?}", activity);
}

/// Powers the chip and starts its firmware, at the fastest clock that loads it.
fn chip() -> Option<Bcm4335> {
    for (hz, from_epll) in RATES {
        let host = if from_epll { DwMmc::wifi().with_epll(EPLL_INTO_HOST_HZ) } else { DwMmc::wifi() };
        bcm4335::power_off();
        Mct::new().delay_ms(50);
        bcm4335::power_on();
        let loaded = Bcm4335::start(host, hz, true).and_then(|(mut chip, _)| {
            chip.attach()?;
            chip.load_firmware(FIRMWARE, NVRAM)?;
            Ok(chip)
        });
        match loaded {
            Ok(mut chip) => match chip.start_firmware() {
                Ok(_) => {
                    println!("uart_boot: WiFi firmware running, SDIO at {} Hz", hz);
                    return Some(chip);
                }
                Err(error) => println!("uart_boot: WiFi firmware start ERROR {:?}", error),
            },
            Err(error) => println!("uart_boot: WiFi at {} Hz: {:?}", hz, error),
        }
    }
    bcm4335::power_off();
    None
}

/// The strongest access point of the network in a scan, with its RSN element.
fn find_network(chip: &mut Bcm4335, ssid: &str) -> Result<Option<(Bss, [u8; RSN_MAX], usize)>, Error> {
    chip.prepare_radio()?;
    let mut best: Option<(Bss, [u8; RSN_MAX], usize)> = None;
    chip.scan(SCAN_TIMEOUT_MS, |bss, rsn| {
        let named = &bss.ssid[..usize::from(bss.ssid_length)] == ssid.as_bytes();
        if named && rsn.len() <= RSN_MAX && best.is_none_or(|(b, _, _)| bss.rssi > b.rssi) {
            let mut copy = [0; RSN_MAX];
            copy[..rsn.len()].copy_from_slice(rsn);
            best = Some((*bss, copy, rsn.len()));
        }
    })?;
    Ok(best)
}

/// Brings WiFi up and serves HTTP and the UART until an image starts. Returns if WiFi does not
/// come up, for the UART alone.
pub fn run(args: &exynos_5410_rs::BootArgs) {
    let Some((ssid, passphrase)) = network() else { return };
    let begin = Mct::new().micros();
    let Some(mut chip) = chip() else { return };
    let own = match chip.mac_address() {
        Ok(mac) => mac,
        Err(error) => {
            println!("uart_boot: WiFi ERROR {:?}", error);
            bcm4335::power_off();
            return;
        }
    };
    let target = match find_network(&mut chip, ssid) {
        Ok(Some(target)) => target,
        Ok(None) => {
            println!("uart_boot: WiFi: \"{}\" not in the scan", ssid);
            bcm4335::power_off();
            return;
        }
        Err(error) => {
            println!("uart_boot: WiFi scan ERROR {:?}", error);
            bcm4335::power_off();
            return;
        }
    };
    let (bss, rsn, rsn_length) = target;
    let key = crypto::wpa_key(passphrase.as_bytes(), ssid.as_bytes());
    let pool = crypto::Hmac::new(&own).sign(&[
        &Mct::new().micros().to_le_bytes(),
        &bss.rssi.to_le_bytes(),
        &rsn[..rsn_length],
        &chip.frames_read().to_le_bytes(),
    ]);
    let mut nonce = [0; 32];
    crypto::prf(&pool, b"Init Counter", &Mct::new().micros().to_le_bytes(), &mut nonce);
    let Some(mut supplicant) = Supplicant::new(key, own, bss.bssid, &rsn[..rsn_length], nonce) else {
        println!("uart_boot: WiFi: the access point asks for what this cannot do");
        bcm4335::power_off();
        return;
    };
    if let Err(error) = chip.connect(ssid.as_bytes(), &mut supplicant, JOIN_TIMEOUT_MS, report) {
        println!("uart_boot: WiFi join ERROR {:?}", error);
        bcm4335::power_off();
        return;
    }
    println!("uart_boot: WiFi joined \"{}\", channel {}, {} dBm", ssid, bss.channel, bss.rssi);
    let seed = u64::from_le_bytes([nonce[0], nonce[1], nonce[2], nonce[3], nonce[4], nonce[5], nonce[6], nonce[7]]);
    serve(&mut chip, &mut supplicant, own, seed, begin, args);
    bcm4335::power_off();
}

/// Where one HTTP connection is.
#[derive(Clone, Copy)]
enum Http {
    /// Reading the request head: bytes so far.
    Head(usize),
    /// Taking a body into the stage: its length, bytes so far, the CRC sent, when it began.
    Body { length: usize, done: usize, want: Option<u32>, begin: u64 },
    /// The answer is out; closing. With an image to start, its length.
    Closing { start: Option<usize>, since: u64 },
}

struct Server<'a> {
    device: WifiDevice<'a>,
    interface: Interface,
    sockets: SocketSet<'a>,
    dhcp: SocketHandle,
    http: SocketHandle,
    state: Http,
    request: [u8; REQUEST_MAX],
}

fn serve(
    chip: &mut Bcm4335,
    supplicant: &mut Supplicant,
    own: [u8; 6],
    seed: u64,
    begin: u64,
    args: &exynos_5410_rs::BootArgs,
) {
    let mut device = WifiDevice::new(chip, supplicant, report);
    let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(own)));
    config.random_seed = seed;
    let interface = Interface::new(config, &mut device, now());
    let mut storage = [SocketStorage::EMPTY; SOCKETS];
    let mut sockets = SocketSet::new(&mut storage[..]);
    let options = [DhcpOption { kind: 12, data: HOSTNAME.as_bytes() }];
    let mut dhcp_socket = dhcpv4::Socket::new();
    dhcp_socket.set_outgoing_options(&options);
    let dhcp = sockets.add(dhcp_socket);
    let mut rx = [0; SERVER_RX];
    let mut tx = [0; SERVER_TX];
    let mut socket = tcp::Socket::new(tcp::SocketBuffer::new(&mut rx[..]), tcp::SocketBuffer::new(&mut tx[..]));
    socket.set_timeout(Some(TCP_TIMEOUT));
    let http = sockets.add(socket);
    let mut server = Server {
        device,
        interface,
        sockets,
        dhcp,
        http,
        state: Http::Head(0),
        request: [0; REQUEST_MAX],
    };

    let mut address = None;
    let dhcp_begin = Mct::new().micros();
    let uart = console::uart();
    let mut window = [0u8; 8];
    let mut bad_frames = 0;
    let mut reported_superframes = 0;
    loop {
        server.interface.poll(now(), &mut server.device, &mut server.sockets);
        if let Some(error) = server.device.failure() {
            println!("uart_boot: WiFi stopped: {:?}; UART only", error);
            return;
        }
        if let Some(dhcpv4::Event::Configured(config)) = server.sockets.get_mut::<dhcpv4::Socket>(server.dhcp).poll() {
            server.interface.update_ip_addrs(|addresses| {
                addresses.clear();
                let _ = addresses.push(IpCidr::Ipv4(config.address));
            });
            if let Some(router) = config.router {
                let _ = server.interface.routes_mut().add_default_ipv4_route(router);
            }
            if address.is_none() {
                println!(
                    "uart_boot: http://{}/ ({}), {} ms after power-on of the chip: POST /boot",
                    config.address.address(),
                    HOSTNAME,
                    ms_since(begin)
                );
                println!("uart_boot: send a .bin (UART, or tools/httpboot.py)");
            }
            address = Some(config.address.address());
        }
        if address.is_none() && ms_since(dhcp_begin) > DHCP_TIMEOUT_MS {
            println!("uart_boot: no address by DHCP in {} ms; still trying", DHCP_TIMEOUT_MS);
            println!("uart_boot: send a .bin (UART)");
            address = Some(smoltcp::wire::Ipv4Address::UNSPECIFIED);
        }
        let superframes = server.device.chip().superframes();
        if superframes != reported_superframes {
            if reported_superframes == 0 {
                println!("uart_boot: WiFi: the chip sends superframes; split");
            }
            reported_superframes = superframes;
        }
        let bad = server.device.chip().bad_frames();
        if bad != bad_frames && bad_frames < BAD_FRAMES_SHOWN {
            bad_frames = bad;
            let (history, last) = server.device.chip().frame_history();
            println!("uart_boot: WiFi bad frame {} (recovered); headers before, oldest first:", bad);
            for (hardware, software, read) in history {
                println!("  {:08x} {:08x} read {}", hardware, software, read);
            }
            println!("  bad frame's first bytes: {:02x?}", last);
        }
        if let Some(len) = server.http_step() {
            crate::start(len, args);
        }
        // The UART protocol, a byte at a time between polls.
        if let Some(byte) = uart.try_read_byte() {
            window.copy_within(1.., 0);
            window[7] = byte;
            if &window == crate::MAGIC_BOOT {
                window = [0; 8];
                match crate::receive(Mct::new()) {
                    Ok(len) => crate::start(len, args),
                    Err(_) => println!("uart_boot: waiting again"),
                }
            } else {
                crate::key(byte, args);
            }
        }
    }
}

impl Server<'_> {
    /// Moves the HTTP connection on. `Some(length)` when a checked image is to start.
    fn http_step(&mut self) -> Option<usize> {
        let socket = self.sockets.get_mut::<tcp::Socket>(self.http);
        match self.state {
            Http::Closing { start, since } => {
                if socket.state() == tcp::State::Closed || ms_since(since) > ANSWER_LINGER_MS {
                    socket.abort();
                    self.state = Http::Head(0);
                    return start;
                }
                None
            }
            _ if !socket.is_open() => {
                let _ = socket.listen(HTTP_PORT);
                self.state = Http::Head(0);
                None
            }
            Http::Head(filled) => {
                if !socket.can_recv() {
                    return None;
                }
                let read = socket.recv_slice(&mut self.request[filled..]).unwrap_or(0);
                let filled = filled + read;
                match find(&self.request[..filled], b"\r\n\r\n") {
                    Some(at) => self.head(at + 4, filled),
                    None if filled == REQUEST_MAX => {
                        self.answer("431 Request Header Fields Too Large", b"Head too long\n", None);
                    }
                    None => self.state = Http::Head(filled),
                }
                None
            }
            Http::Body { length, done, want, begin } => {
                let stage = crate::staged(length);
                let read = socket.recv_slice(&mut stage[done..]).unwrap_or(0);
                let done = done + read;
                if done < length {
                    if !socket.may_recv() {
                        println!("uart_boot: ERROR HTTP body ended after {} of {} bytes", done, length);
                        socket.abort();
                        self.state = Http::Head(0);
                    } else {
                        self.state = Http::Body { length, done, want, begin };
                    }
                    return None;
                }
                self.body(length, want, begin);
                None
            }
        }
    }

    /// A whole request head is in: the first `head_end` of `filled` bytes.
    fn head(&mut self, head_end: usize, filled: usize) {
        let head = &self.request[..head_end];
        let line_end = find(head, b"\r\n").unwrap_or(head.len());
        let mut words = head[..line_end].split(|&byte| byte == b' ');
        let method = words.next().unwrap_or(b"");
        let path = words.next().unwrap_or(b"");
        match (method, path) {
            (b"POST" | b"PUT", b"/boot") => {}
            (b"GET", b"/") => return self.answer("200 OK", USAGE, None),
            (b"GET", _) => return self.answer("404 Not Found", b"Not found: GET /, POST /boot\n", None),
            _ => return self.answer("405 Method Not Allowed", b"GET /, POST /boot\n", None),
        }
        let length = header(head, b"content-length").and_then(parse_decimal);
        let want = header(head, b"x-crc32").and_then(parse_hex);
        let expect = header(head, b"expect").is_some_and(|value| value.eq_ignore_ascii_case(b"100-continue"));
        let Some(length) = length else {
            return self.answer("411 Length Required", b"Send a Content-Length\n", None);
        };
        if !(1..=MAX_LEN).contains(&length) {
            return self.answer("413 Content Too Large", b"At most 64 MiB\n", None);
        }
        let socket = self.sockets.get_mut::<tcp::Socket>(self.http);
        if expect {
            let _ = socket.send_slice(CONTINUE);
        }
        let peer = socket.remote_endpoint().map(|endpoint| endpoint.addr);
        println!("uart_boot: receiving {} bytes over HTTP from {:?}", length, peer);
        let stage = crate::staged(length);
        let early = (filled - head_end).min(length);
        stage[..early].copy_from_slice(&self.request[head_end..head_end + early]);
        let begin = Mct::new().micros();
        if early == length {
            return self.body(length, want, begin);
        }
        self.state = Http::Body { length, done: early, want, begin };
    }

    /// The whole body is at the stage: check it and answer.
    fn body(&mut self, length: usize, want: Option<u32>, begin: u64) {
        let stage = crate::staged(length);
        let ms = ms_since(begin).max(1);
        let got = crc::crc32(stage);
        println!(
            "uart_boot: {} bytes in {} ms, {} KiB/s, CRC {:#010x}; {} superframes, {} bad frames so far",
            length,
            ms,
            length as u64 * 1000 / 1024 / ms,
            got,
            self.device.chip().superframes(),
            self.device.chip().bad_frames()
        );
        if let Some(want) = want
            && want != got
        {
            println!("uart_boot: ERROR CRC {:#010x}, sent {:#010x}", got, want);
            return self.answer("400 Bad Request", b"CRC mismatch: X-CRC32 does not match the body\n", None);
        }
        let Some(len) = kernel_of(stage) else {
            return self.answer("400 Bad Request", b"boot.img header out of range\n", None);
        };
        if !crate::has_zimage_magic() {
            println!("uart_boot: ERROR no zImage magic at {:#x}", crate::ZIMAGE_MAGIC_OFFSET);
            return self.answer("400 Bad Request", b"No zImage magic at 0x24: send a .bin from make bin\n", None);
        }
        println!("uart_boot: CRC OK");
        self.answer("200 OK", b"CRC OK; starting\n", Some(len));
    }

    /// Sends a whole answer and closes; `start` is the image to run once it is out.
    fn answer(&mut self, status: &str, body: &[u8], start: Option<usize>) {
        let socket = self.sockets.get_mut::<tcp::Socket>(self.http);
        let mut head = Text::new();
        let _ = core::fmt::write(
            &mut head,
            format_args!(
                "HTTP/1.1 {}\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                status,
                body.len()
            ),
        );
        let _ = socket.send_slice(head.bytes());
        let _ = socket.send_slice(body);
        socket.close();
        self.state = Http::Closing { start, since: Mct::new().micros() };
    }
}

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|window| window == needle)
}

/// The value of header `name` (lower case) in a request head, trimmed.
fn header<'a>(head: &'a [u8], name: &[u8]) -> Option<&'a [u8]> {
    head.split(|&byte| byte == b'\n').skip(1).find_map(|line| {
        let colon = line.iter().position(|&byte| byte == b':')?;
        line[..colon].eq_ignore_ascii_case(name).then(|| line[colon + 1..].trim_ascii())
    })
}

fn parse_decimal(text: &[u8]) -> Option<usize> {
    if text.is_empty() || text.len() > 10 {
        return None;
    }
    text.iter().try_fold(0usize, |value, &byte| {
        byte.is_ascii_digit().then(|| value.checked_mul(10)?.checked_add(usize::from(byte - b'0')))?
    })
}

fn parse_hex(text: &[u8]) -> Option<u32> {
    let text = text.strip_prefix(b"0x").unwrap_or(text);
    if text.is_empty() || text.len() > 8 {
        return None;
    }
    text.iter().try_fold(0u32, |value, &byte| Some((value << 4) | (byte as char).to_digit(16)?))
}

/// The image at the stage: all of it, or the kernel of a `boot.img`, moved to the start.
/// `None` for a `boot.img` header that points outside.
fn kernel_of(stage: &mut [u8]) -> Option<usize> {
    if !stage.starts_with(ANDROID_MAGIC) {
        return Some(stage.len());
    }
    let field = |at: usize| Some(u32::from_le_bytes(stage.get(at..at + 4)?.try_into().ok()?) as usize);
    // boot_img_hdr: kernel_size at 8, page_size at 36; the kernel starts one page in.
    let (size, page) = (field(8)?, field(36)?);
    let end = page.checked_add(size)?;
    if page == 0 || end > stage.len() {
        return None;
    }
    stage.copy_within(page..end, 0);
    println!("uart_boot: boot.img, kernel of {} bytes", size);
    Some(size)
}

/// Text built with `write!`, up to 256 bytes; more is dropped.
struct Text {
    bytes: [u8; 256],
    len: usize,
}

impl Text {
    const fn new() -> Self {
        Self { bytes: [0; 256], len: 0 }
    }

    fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

impl core::fmt::Write for Text {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        let take = text.len().min(self.bytes.len() - self.len);
        self.bytes[self.len..self.len + take].copy_from_slice(&text.as_bytes()[..take]);
        self.len += take;
        Ok(())
    }
}
