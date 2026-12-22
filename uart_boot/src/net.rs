//! Images over WiFi: the chip brought up as in `wifi_test` (SDIO at 50 MHz), its firmware and
//! the network to join from USERDATA's `system/` ([`crate::storage`]) or else built in, WPA2,
//! `smoltcp` with DHCP, and an HTTP server on port 80, polled together with the UART protocol
//! of [`crate`].
//!
//! # HTTP
//!
//! | Request | Does |
//! |---|---|
//! | `GET /` | a page saying what is here |
//! | `GET /info` | SBOOT's command line, whether it is a charger's power-on, the PMIC's power-on and -off causes |
//! | `POST /boot` (or `PUT`) | runs the body from RAM, like `EXYNBOOT` |
//! | `POST /save` (or `PUT`) | saves the body as the application to boot (`ferrite/ferrite.bin`), then runs it |
//! | `POST /system/<NAME>` (or `PUT`) | saves the body as `system/<NAME>` on USERDATA: `wifi.txt`, `wififw.bin`, `wifinv.txt` |
//! | `POST /tree` (or `PUT`), `/tree/<PATH>` | unpacks the body, a tar archive, packed with gzip or not, onto USERDATA from its root (or below `<PATH>`): directories made, files written over the ones there, everything else left |
//! | `POST /format`, the body `erase USERDATA` | formats USERDATA as our ext4, ERASING everything on it: the saved application and `system/` too. Any other body is refused, and so is a partition that is not where this phone has it |
//! | `PUT /fs/<PATH>` (or `POST`) | makes the file `<PATH>` hold the body (which may be empty), its directories made; with a `/` at the end, makes the directory |
//! | `DELETE /fs/<PATH>` | removes the file, or the empty directory |
//! | `GET /fs/<PATH>` | a directory's entries (directories with a `/`, files with their size), or a file's size |
//!
//! `/tree` and `/fs` are for the files of the system an application starts from USERDATA (its
//! `/bin`, `/sbin`, `/usr/lib`, ...): `tools/httpboot.py --tree`, `--put`, `--mkdir`,
//! `--delete`, `--ls`. A `<PATH>` is from the root, `%XX` taken for bytes a URL cannot hold. The
//! answer says what was done, or why not.
//!
//! For `/boot` the body is a `.bin`, or a `boot.img` whose kernel is then taken. A body needs a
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
//! many routers then resolve. The 4412 crate's `/flash` is not here.
//!
//! A `POST` holds the saved application back this power-on ([`crate::hold`]); with none,
//! [`HTTP_WINDOW_MS`] after the address came, it boots ([`crate::load_saved`]).
//!
//! # State
//!
//! The MMU and caches are on while this runs; [`crate::start`] turns them off before the jump.
//! No interrupts: everything is polled.

use exynos_5410_rs::drivers::bcm4335::{self, Activity, Bcm4335};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::wifi_device::WifiDevice;
use exynos_5410_rs::wpa::Supplicant;
use alloc::string::String;
use alloc::vec::Vec;

use exynos_5410_rs::wifi::{self, JoinError, Joined};
use exynos_5410_rs::{console, println};
use smoltcp::iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage};
use smoltcp::socket::{dhcpv4, tcp};
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{DhcpOption, EthernetAddress, HardwareAddress, IpCidr};

use crate::{MAX_LEN, archive, crc, storage};

static FIRMWARE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bcmdhd_sta.bin"));
static NVRAM: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/nvram_net.txt"));
static NETWORK: &str = include_str!(concat!(env!("OUT_DIR"), "/network.txt"));

/// The name given to DHCP (option 12).
pub const HOSTNAME: &str = "exynos5410";
const DHCP_TIMEOUT_MS: u64 = 15_000;
/// How long HTTP is served after the address came before the saved application boots.
pub const HTTP_WINDOW_MS: u64 = 5000;

const HTTP_PORT: u16 = 80;
/// Room for a body in flight: the window offered to the sender.
const SERVER_RX: usize = 32 * 1024;
/// Room for an answer: the longest is a directory's listing, cut to fit.
const SERVER_TX: usize = 8 * 1024;
const LISTING_MAX: usize = SERVER_TX - 512;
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
POST (or PUT) a .bin to /save to save it as the application to boot (ferrite/ferrite.bin), then run it.\n\
POST (or PUT) a file to /system/<NAME> to save it on USERDATA (wifi.txt, wififw.bin, wifinv.txt).\n\
POST (or PUT) a tar or tar.gz to /tree (or /tree/<PATH>) to unpack it onto USERDATA.\n\
POST the words \"erase USERDATA\" to /format to make USERDATA an empty ext4: that ERASES all of it.\n\
PUT a file to /fs/<PATH>, or nothing to /fs/<PATH>/ for a directory; DELETE /fs/<PATH>; GET /fs/<PATH>.\n\
GET /info: SBOOT's command line and the power-on's cause.\n\
Optional header X-CRC32: <8 hex digits>, the CRC-32 of the body.\n\
curl --data-binary @app.bin http://<this address>/boot\n";

/// What WiFi needs, and where each came from.
pub struct Settings {
    firmware: &'static [u8],
    nvram: &'static [u8],
    ssid: String,
    passphrase: String,
}

/// One file of `system/`, else the build's copy; `None` if neither has it.
fn file(name: &str, built_in: &'static [u8]) -> Option<&'static [u8]> {
    match storage::read_file(name) {
        Ok(data) if !data.is_empty() => {
            println!("uart_boot: {}/{} from USERDATA, {} bytes", storage::DIR, name, data.len());
            return Some(Vec::leak(data));
        }
        Ok(_) => println!("uart_boot: {}/{} is empty", storage::DIR, name),
        Err(storage::Error::NotFound) => {}
        Err(error) => println!("uart_boot: {}/{}: {:?}", storage::DIR, name, error),
    }
    (!built_in.is_empty()).then(|| {
        println!("uart_boot: {} built in, {} bytes", name, built_in.len());
        built_in
    })
}

/// The firmware, the NVRAM and the network: from USERDATA, else built in. `None`, and why
/// printed, when one is missing.
pub fn settings() -> Option<Settings> {
    let firmware = file(storage::FIRMWARE_FILE, FIRMWARE);
    let nvram = file(storage::NVRAM_FILE, NVRAM);
    let network = file(storage::WIFI_FILE, NETWORK.as_bytes())
        .and_then(|text| wifi::parse_network(core::str::from_utf8(text).ok()?))
        .map(|(ssid, passphrase)| (String::from(ssid), String::from(passphrase)));
    match (firmware, nvram, network) {
        (Some(firmware), Some(nvram), Some((ssid, passphrase))) => Some(Settings { firmware, nvram, ssid, passphrase }),
        (firmware, nvram, network) => {
            println!(
                "uart_boot: no WiFi: missing{}{}{} (POST /system/<NAME> them over WiFi from a build that has them)",
                if firmware.is_none() { " wififw.bin" } else { "" },
                if nvram.is_none() { " wifinv.txt" } else { "" },
                if network.is_none() { " wifi.txt (a name and an 8-63 character passphrase)" } else { "" }
            );
            None
        }
    }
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

/// Brings WiFi up and serves HTTP and the UART until an image starts. Returns if WiFi does not
/// come up, for the UART alone.
pub fn run(settings: &Settings, args: &exynos_5410_rs::BootArgs) {
    let (ssid, passphrase) = (settings.ssid.as_str(), settings.passphrase.as_str());
    let begin = Mct::new().micros();
    let joined = match wifi::join(settings.firmware, settings.nvram, ssid, passphrase, report) {
        Ok(joined) => joined,
        Err(JoinError::NotFound) => {
            println!("uart_boot: WiFi: \"{}\" not in the scan", ssid);
            return;
        }
        Err(error) => {
            println!("uart_boot: WiFi ERROR {:?}", error);
            return;
        }
    };
    let Joined { mut chip, mut supplicant, mac, bss, sdio_hz, seed, .. } = joined;
    println!("uart_boot: WiFi firmware running, SDIO at {} Hz", sdio_hz);
    println!("uart_boot: WiFi joined \"{}\", channel {}, {} dBm", ssid, bss.channel, bss.rssi);
    serve(&mut chip, &mut supplicant, mac, seed, begin, args);
    bcm4335::power_off();
}

/// Where one HTTP connection is. (A body's target holds a path: the variants differ in size,
/// and there is one of these.)
#[derive(Clone, Copy)]
#[allow(clippy::large_enum_variant)]
enum Http {
    /// Reading the request head: bytes so far.
    Head(usize),
    /// Taking a body into the stage: its length, bytes so far, the CRC sent, when it began, and
    /// what it is for.
    Body { length: usize, done: usize, want: Option<u32>, begin: u64, save: Target },
    /// The answer is out; closing. With an image to start, its length.
    Closing { start: Option<usize>, since: u64 },
}

/// What a body is for.
#[derive(Clone, Copy)]
enum Target {
    /// An image to run.
    Boot,
    /// An image to save as the application to boot, then run.
    Save,
    /// A file of `system/`.
    System(Name),
    /// A tar archive to unpack below this path.
    Tree(Path),
    /// A file anywhere on USERDATA.
    File(Path),
    /// A directory to make; the body is ignored.
    Directory(Path),
    /// USERDATA formatted, if the body is [`FORMAT_WORDS`].
    Format,
}

/// What a `POST /format` must hold to be meant: nothing sends these by accident.
const FORMAT_WORDS: &[u8] = b"erase USERDATA";

/// A path on USERDATA, clean ([`storage::clean_path`]).
#[derive(Clone, Copy)]
struct Path {
    bytes: [u8; archive::PATH_MAX + 1],
    len: usize,
}

impl Path {
    /// The path a URL names after its prefix: `%XX` decoded, then cleaned.
    fn new(url: &[u8]) -> Option<Self> {
        let mut decoded = Vec::with_capacity(url.len());
        let mut rest = url;
        while let Some((&byte, after)) = rest.split_first() {
            rest = after;
            if byte != b'%' {
                decoded.push(byte);
                continue;
            }
            let digits = core::str::from_utf8(rest.get(..2)?).ok()?;
            decoded.push(u8::from_str_radix(digits, 16).ok()?);
            rest = &rest[2..];
        }
        let clean = crate::tree::clean_path(core::str::from_utf8(&decoded).ok()?)?;
        let mut bytes = [0; archive::PATH_MAX + 1];
        bytes[..clean.len()].copy_from_slice(clean.as_bytes());
        Some(Self { bytes, len: clean.len() })
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("/")
    }
}

/// The prefixes of the requests about USERDATA's files.
const TREE_PATH: &[u8] = b"/tree";
const FS_PATH: &[u8] = b"/fs/";
const BAD_PATH: &[u8] = b"A path from the root, without .. in it, at most 255 bytes\n";

/// A file name of `system/`.
#[derive(Clone, Copy)]
struct Name {
    bytes: [u8; storage::NAME_MAX],
    len: usize,
}

impl Name {
    fn new(name: &[u8]) -> Option<Self> {
        if !storage::valid_name(name) {
            return None;
        }
        let mut bytes = [0; storage::NAME_MAX];
        bytes[..name.len()].copy_from_slice(name);
        Some(Self { bytes, len: name.len() })
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("?")
    }
}

/// The prefix of `POST /system/<NAME>`.
const SYSTEM_PATH: &[u8] = b"/system/";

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
    // when the address came (or DHCP was given up on): the window for HTTP starts
    let mut ready: Option<u64> = None;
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
                ready = Some(Mct::new().micros());
            }
            address = Some(config.address.address());
        }
        if address.is_none() && ms_since(dhcp_begin) > DHCP_TIMEOUT_MS {
            println!("uart_boot: no address by DHCP in {} ms; still trying", DHCP_TIMEOUT_MS);
            println!("uart_boot: send a .bin (UART)");
            address = Some(smoltcp::wire::Ipv4Address::UNSPECIFIED);
            ready = Some(Mct::new().micros());
        }
        // nothing asked for this loader in the window: the saved application
        if let Some(since) = ready
            && !crate::stay()
            && matches!(server.state, Http::Head(0))
            && ms_since(since) > HTTP_WINDOW_MS
            && let Some(len) = crate::load_saved()
        {
            crate::start(len, args);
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
                socket.set_timeout(Some(TCP_TIMEOUT));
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
            Http::Body { length, done, want, begin, save } => {
                let stage = crate::staged(length);
                let read = socket.recv_slice(&mut stage[done..]).unwrap_or(0);
                let done = done + read;
                if done < length {
                    if !socket.may_recv() {
                        println!("uart_boot: ERROR HTTP body ended after {} of {} bytes", done, length);
                        socket.abort();
                        self.state = Http::Head(0);
                    } else {
                        self.state = Http::Body { length, done, want, begin, save };
                    }
                    return None;
                }
                self.body(length, want, begin, save);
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
        let save = match (method, path) {
            (b"POST" | b"PUT", b"/boot") => Target::Boot,
            (b"POST" | b"PUT", b"/save") => Target::Save,
            (b"POST" | b"PUT", path) if path.starts_with(SYSTEM_PATH) => match Name::new(&path[SYSTEM_PATH.len()..]) {
                Some(name) => Target::System(name),
                None => {
                    return self.answer(
                        "400 Bad Request",
                        b"POST /system/<NAME>: lower case letters, digits, . - _, at most 32 (wifi.txt, wififw.bin, wifinv.txt)\n",
                        None,
                    );
                }
            },
            (b"POST", b"/format") => Target::Format,
            (b"POST" | b"PUT", path) if path == TREE_PATH || path.starts_with(b"/tree/") => {
                match Path::new(&path[TREE_PATH.len()..]) {
                    Some(base) => Target::Tree(base),
                    None => return self.answer("400 Bad Request", BAD_PATH, None),
                }
            }
            (b"POST" | b"PUT", path) if path.starts_with(FS_PATH) => match Path::new(&path[FS_PATH.len()..]) {
                Some(path) if path.as_str() == "/" => return self.answer("400 Bad Request", BAD_PATH, None),
                Some(directory) if path.ends_with(b"/") => Target::Directory(directory),
                Some(file) => Target::File(file),
                None => return self.answer("400 Bad Request", BAD_PATH, None),
            },
            (b"DELETE", path) if path.starts_with(FS_PATH) => {
                let Some(path) = Path::new(&path[FS_PATH.len()..]) else {
                    return self.answer("400 Bad Request", BAD_PATH, None);
                };
                crate::hold("a request over HTTP");
                let result = storage::delete(path.as_str()).map(|()| alloc::format!("removed {}\n", path.as_str()));
                return self.answer_stored(path.as_str(), result);
            }
            (b"GET", path) if path.starts_with(FS_PATH) => {
                let Some(path) = Path::new(&path[FS_PATH.len()..]) else {
                    return self.answer("400 Bad Request", BAD_PATH, None);
                };
                let result = storage::describe(path.as_str(), LISTING_MAX);
                return self.answer_stored(path.as_str(), result);
            }
            (b"GET", b"/") => return self.answer("200 OK", USAGE, None),
            (b"GET", b"/info") => {
                let info = crate::info();
                return self.answer("200 OK", info.as_bytes(), None);
            }
            (b"GET", _) => {
                return self.answer(
                    "404 Not Found",
                    b"Not found: GET /, /info, /fs/<PATH>, POST /boot, /save, /system/<NAME>, /tree, /format, PUT or DELETE /fs/<PATH>\n",
                    None,
                );
            }
            _ => {
                return self.answer(
                    "405 Method Not Allowed",
                    b"GET /, /info, /fs/<PATH>, POST /boot, /save, /system/<NAME>, /tree, /format, PUT or DELETE /fs/<PATH>\n",
                    None,
                );
            }
        };
        crate::hold("a request over HTTP");
        let length = header(head, b"content-length").and_then(parse_decimal);
        let want = header(head, b"x-crc32").and_then(parse_hex);
        let expect = header(head, b"expect").is_some_and(|value| value.eq_ignore_ascii_case(b"100-continue"));
        // A directory has no body: none said is none.
        let Some(length) = length.or(matches!(save, Target::Directory(_)).then_some(0)) else {
            return self.answer("411 Length Required", b"Send a Content-Length\n", None);
        };
        // Only a file may be empty; a directory's body is not read at all.
        let empty_allowed = matches!(save, Target::File(_) | Target::Directory(_));
        if length > MAX_LEN || (length == 0 && !empty_allowed) {
            return self.answer("413 Content Too Large", b"At least 1 byte, at most 64 MiB\n", None);
        }
        if let Target::Directory(path) = save {
            if length != 0 {
                return self.answer("400 Bad Request", b"A path ending in / is a directory: send no body\n", None);
            }
            let result = storage::make_directory(path.as_str()).map(|()| alloc::format!("made {}/\n", path.as_str()));
            return self.answer_stored(path.as_str(), result);
        }
        let socket = self.sockets.get_mut::<tcp::Socket>(self.http);
        if expect {
            let _ = socket.send_slice(CONTINUE);
        }
        let peer = socket.remote_endpoint().map(|endpoint| endpoint.addr);
        match &save {
            Target::System(name) => println!("uart_boot: receiving {}/{}, {} bytes over HTTP from {:?}", storage::DIR, name.as_str(), length, peer),
            Target::Tree(base) => println!("uart_boot: receiving an archive for {}, {} bytes over HTTP from {:?}", base.as_str(), length, peer),
            Target::File(path) => println!("uart_boot: receiving {}, {} bytes over HTTP from {:?}", path.as_str(), length, peer),
            Target::Format => println!("uart_boot: asked to format USERDATA over HTTP by {:?}", peer),
            _ => println!("uart_boot: receiving {} bytes over HTTP from {:?}", length, peer),
        }
        let stage = crate::staged(length);
        let early = (filled - head_end).min(length);
        stage[..early].copy_from_slice(&self.request[head_end..head_end + early]);
        let begin = Mct::new().micros();
        if early == length {
            return self.body(length, want, begin, save);
        }
        self.state = Http::Body { length, done: early, want, begin, save };
    }

    /// The whole body is at the stage: check it and answer.
    fn body(&mut self, length: usize, want: Option<u32>, begin: u64, save: Target) {
        // The peer has sent everything and now waits, saying nothing, while the body is
        // written to the card, which nothing here polls the network during: for a tree that
        // can take longer than a quiet peer is given. The timeout is back with the next
        // connection.
        self.sockets.get_mut::<tcp::Socket>(self.http).set_timeout(None);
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
        if let Target::System(name) = save {
            let begin = Mct::new().micros();
            return match storage::write_file(name.as_str(), stage) {
                Ok(()) => {
                    println!("uart_boot: saved {}/{}, {} bytes, in {} ms", storage::DIR, name.as_str(), length, ms_since(begin));
                    self.answer("200 OK", b"CRC OK; saved\n", None)
                }
                Err(error) => {
                    println!("uart_boot: ERROR saving {}/{}: {:?}", storage::DIR, name.as_str(), error);
                    self.answer("500 Internal Server Error", b"Not saved: see the UART\n", None)
                }
            };
        }
        match save {
            Target::Format => {
                if stage.trim_ascii() != FORMAT_WORDS {
                    return self.answer(
                        "400 Bad Request",
                        b"Nothing erased. POST /format with the body \"erase USERDATA\" formats USERDATA: that ERASES all of it\n",
                        None,
                    );
                }
                println!("uart_boot: formatting USERDATA: everything on it is erased");
                let begin = Mct::new().micros();
                let result = storage::format(begin).map(|done| {
                    alloc::format!(
                        "formatted USERDATA ({}) in {} ms: {} blocks of 4 KiB written, {} of {} free\n",
                        if done.was_ours { "it was ours" } else { "it was not ours" },
                        ms_since(begin),
                        done.written,
                        done.free,
                        done.blocks
                    )
                });
                return self.answer_stored("USERDATA", result);
            }
            Target::Tree(base) => return self.tree(stage, base),
            Target::File(path) => {
                let begin = Mct::new().micros();
                let result = storage::put(path.as_str(), stage)
                    .map(|()| alloc::format!("wrote {}, {} bytes, in {} ms\n", path.as_str(), length, ms_since(begin)));
                return self.answer_stored(path.as_str(), result);
            }
            _ => {}
        }
        let Some(len) = kernel_of(stage) else {
            return self.answer("400 Bad Request", b"boot.img header out of range\n", None);
        };
        if !crate::has_zimage_magic() {
            println!("uart_boot: ERROR no zImage magic at {:#x}", crate::ZIMAGE_MAGIC_OFFSET);
            return self.answer("400 Bad Request", b"No zImage magic at 0x24: send a .bin from make bin\n", None);
        }
        println!("uart_boot: CRC OK");
        if let Target::Save = save {
            let begin = Mct::new().micros();
            let image = &crate::staged(len)[..];
            return match storage::save(image, crc::crc32(image)) {
                Ok(()) => {
                    println!("uart_boot: saved {}/{}, {} bytes, in {} ms", storage::SAVED_DIR, storage::SAVED_FILE, len, ms_since(begin));
                    self.answer("200 OK", b"CRC OK; saved; starting\n", Some(len))
                }
                Err(error) => {
                    println!("uart_boot: ERROR saving {}/{}: {:?}", storage::SAVED_DIR, storage::SAVED_FILE, error);
                    self.answer("500 Internal Server Error", b"Not saved, not started: see the UART\n", None)
                }
            };
        }
        self.answer("200 OK", b"CRC OK; starting\n", Some(len));
    }

    /// The archive at the stage, opened if it is packed, unpacked below `base`.
    fn tree(&mut self, packed: &[u8], base: Path) {
        let begin = Mct::new().micros();
        let tar = if archive::is_gzip(packed) {
            let room = crate::unpack_room();
            match archive::gunzip(packed, room) {
                Ok(length) => {
                    println!("uart_boot: the archive opens to {} bytes, in {} ms", length, ms_since(begin));
                    &room[..length]
                }
                Err(error) => return self.answer_stored(base.as_str(), Err(storage::Error::Archive(error))),
            }
        } else {
            packed
        };
        let result = storage::unpack(tar, base.as_str()).map(|done| {
            alloc::format!(
                "unpacked below {}: {} files ({} bytes), {} directories made, {} entries left out (links, devices), in {} ms\n",
                base.as_str(),
                done.files,
                done.bytes,
                done.directories,
                done.skipped,
                ms_since(begin)
            )
        });
        self.answer_stored(base.as_str(), result)
    }

    /// Answers a request about USERDATA's files with what was done, also on the UART, or why
    /// it was not.
    fn answer_stored(&mut self, path: &str, result: Result<String, storage::Error>) {
        use storage::Error;
        match result {
            Ok(text) => {
                // A listing is the answer alone; what was changed is said on the UART too.
                if text.lines().count() == 1 {
                    println!("uart_boot: {}", text.trim_end());
                }
                self.answer("200 OK", text.as_bytes(), None)
            }
            Err(error) => {
                println!("uart_boot: ERROR {}: {:?}", path, error);
                let status = match error {
                    Error::NotFound | Error::Ext4(exynos_5410_ext4::ext4_rs::Error::NotFound) => "404 Not Found",
                    Error::Archive(_) | Error::BadPath => "400 Bad Request",
                    Error::Ext4(_) => "409 Conflict",
                    _ => "500 Internal Server Error",
                };
                let text = alloc::format!("{}: {:?}\n", path, error);
                self.answer(status, text.as_bytes(), None)
            }
        }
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
