//! The IP side of the test, on `smoltcp` through [`WifiDevice`]: a DHCP lease, pings to the
//! router and to a public host, a web page fetched over TCP, then pings answered and a small web
//! page served until a key comes on the UART. The 4412 crate's `Station`, smaller.

use exynos_5410_rs::console;
use exynos_5410_rs::drivers::bcm4335::{Activity, Bcm4335, Error};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::wifi_device::WifiDevice;
use exynos_5410_rs::println;
use exynos_5410_rs::wpa::Supplicant;
use smoltcp::iface::{Config, Interface, SocketHandle, SocketSet, SocketStorage};
use smoltcp::phy::{Device, DeviceCapabilities};
use smoltcp::socket::{dhcpv4, icmp, tcp};
use smoltcp::time::{Duration, Instant};
use smoltcp::wire::{EthernetAddress, HardwareAddress, Icmpv4Packet, Icmpv4Repr, IpAddress, IpCidr, Ipv4Address};

/// How long DHCP may take.
const DHCP_TIMEOUT_MS: u64 = 30_000;
/// Pings per host, their interval, how long each may take, their ID and data.
const PINGS: u16 = 4;
const PING_INTERVAL_MS: u64 = 1_000;
const PING_TIMEOUT_MS: u64 = 3_000;
const PING_ID: u16 = 0x5410;
const PING_DATA: [u8; 56] = [0x5A; 56];
/// A host on the internet to ping, and a web server to fetch from.
const PUBLIC_HOST: Ipv4Address = Ipv4Address::new(8, 8, 8, 8);
const PUBLIC_WEB: Ipv4Address = Ipv4Address::new(1, 1, 1, 1);
const PUBLIC_WEB_REQUEST: &[u8] = b"GET / HTTP/1.0\r\nHost: 1.1.1.1\r\nConnection: close\r\n\r\n";
/// How long each TCP step may take, and the first local port.
const TCP_TIMEOUT_MS: u64 = 5_000;
const LOCAL_PORT_BASE: u16 = 49152;
/// The port the page is served on, and how long a quiet peer is kept.
const HTTP_PORT: u16 = 80;
const TCP_IDLE_TIMEOUT: Duration = Duration::from_secs(10);
/// Sockets: DHCP, ping, the client, the server.
const SOCKETS: usize = 4;

fn now() -> Instant {
    Instant::from_micros(Mct::new().micros() as i64)
}

fn ms_since(begin: u64) -> u64 {
    (Mct::new().micros() - begin) / 1000
}

struct Station<'a> {
    device: WifiDevice<'a>,
    interface: Interface,
    sockets: SocketSet<'a>,
    dhcp: SocketHandle,
    ping: SocketHandle,
    client: SocketHandle,
    server: SocketHandle,
    capabilities: DeviceCapabilities,
    gateway: Option<Ipv4Address>,
    address: Option<Ipv4Address>,
    requests: u32,
}

impl Station<'_> {
    /// Runs the stack once, and applies what DHCP decided. Returns a new address, if one came.
    /// An error is the connection ending.
    fn poll(&mut self) -> Result<Option<Ipv4Address>, Error> {
        self.interface.poll(now(), &mut self.device, &mut self.sockets);
        if let Some(failure) = self.device.failure() {
            return Err(failure);
        }
        match self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp).poll() {
            None => Ok(None),
            Some(dhcpv4::Event::Deconfigured) => {
                if self.address.is_some() {
                    println!("DHCP: address lost");
                }
                self.address = None;
                self.interface.update_ip_addrs(|addresses| addresses.clear());
                self.interface.routes_mut().remove_default_ipv4_route();
                Ok(None)
            }
            Some(dhcpv4::Event::Configured(config)) => {
                println!("DHCP: address {}", config.address);
                self.interface.update_ip_addrs(|addresses| {
                    addresses.clear();
                    let _ = addresses.push(IpCidr::Ipv4(config.address));
                });
                match config.router {
                    Some(router) => {
                        println!("DHCP: router {}", router);
                        let _ = self.interface.routes_mut().add_default_ipv4_route(router);
                    }
                    None => {
                        println!("DHCP: no router");
                        self.interface.routes_mut().remove_default_ipv4_route();
                    }
                }
                for server in &config.dns_servers {
                    println!("DHCP: name server {}", server);
                }
                self.gateway = config.router;
                self.address = Some(config.address.address());
                Ok(self.address)
            }
        }
    }

    fn run_for(&mut self, ms: u64) -> Result<(), Error> {
        let begin = Mct::new().micros();
        while ms_since(begin) < ms {
            self.poll()?;
        }
        Ok(())
    }

    /// Pings a host [`PINGS`] times; returns how many answered.
    fn ping(&mut self, host: Ipv4Address) -> Result<u16, Error> {
        let mut answers = 0;
        for sequence in 1..=PINGS {
            let begin = Mct::new().micros();
            if self.send_ping(host, sequence) && self.wait_for_reply(host, sequence)? {
                println!("  reply {}: {} us", sequence, Mct::new().micros() - begin);
                answers += 1;
            } else {
                println!("  reply {}: none", sequence);
            }
            if sequence != PINGS {
                self.run_for(PING_INTERVAL_MS)?;
            }
        }
        Ok(answers)
    }

    fn send_ping(&mut self, host: Ipv4Address, sequence: u16) -> bool {
        let request = Icmpv4Repr::EchoRequest { ident: PING_ID, seq_no: sequence, data: &PING_DATA };
        let socket = self.sockets.get_mut::<icmp::Socket>(self.ping);
        let Ok(buffer) = socket.send(request.buffer_len(), IpAddress::Ipv4(host)) else {
            return false;
        };
        request.emit(&mut Icmpv4Packet::new_unchecked(buffer), &self.capabilities.checksum);
        true
    }

    fn wait_for_reply(&mut self, host: Ipv4Address, sequence: u16) -> Result<bool, Error> {
        let begin = Mct::new().micros();
        while ms_since(begin) < PING_TIMEOUT_MS {
            self.poll()?;
            let socket = self.sockets.get_mut::<icmp::Socket>(self.ping);
            while let Ok((payload, source)) = socket.recv() {
                let Ok(packet) = Icmpv4Packet::new_checked(payload) else { continue };
                let Ok(reply) = Icmpv4Repr::parse(&packet, &self.capabilities.checksum) else { continue };
                if source == IpAddress::Ipv4(host)
                    && matches!(reply, Icmpv4Repr::EchoReply { seq_no, .. } if seq_no == sequence)
                {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    fn wait_for_client(&mut self, done: impl Fn(&tcp::Socket) -> bool) -> Result<bool, Error> {
        let begin = Mct::new().micros();
        while ms_since(begin) < TCP_TIMEOUT_MS {
            self.poll()?;
            if done(self.sockets.get::<tcp::Socket>(self.client)) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Fetches `/` from a web server over TCP and reports the answer's first line and size.
    fn fetch(&mut self, host: Ipv4Address) -> Result<(), Error> {
        let local_port = LOCAL_PORT_BASE | (Mct::new().micros() as u16 & 0x3FFF);
        let begin = Mct::new().micros();
        let socket = self.sockets.get_mut::<tcp::Socket>(self.client);
        if let Err(error) = socket.connect(self.interface.context(), (IpAddress::Ipv4(host), 80), local_port) {
            println!("  connect: {:?}", error);
            return Ok(());
        }
        if !self.wait_for_client(|s| s.may_send() || !s.is_open())?
            || !self.sockets.get::<tcp::Socket>(self.client).may_send()
        {
            println!("  no connection");
            self.sockets.get_mut::<tcp::Socket>(self.client).abort();
            return Ok(());
        }
        println!("  connected in {} ms from port {}", ms_since(begin), local_port);
        let _ = self.sockets.get_mut::<tcp::Socket>(self.client).send_slice(PUBLIC_WEB_REQUEST);
        let asked = Mct::new().micros();
        let mut line = [0u8; 96];
        let (mut line_length, mut line_done, mut total) = (0, false, 0usize);
        while ms_since(asked) < TCP_TIMEOUT_MS {
            self.poll()?;
            let socket = self.sockets.get_mut::<tcp::Socket>(self.client);
            let mut chunk = [0; 256];
            while let Ok(count) = socket.recv_slice(&mut chunk) {
                if count == 0 {
                    break;
                }
                for &byte in &chunk[..count] {
                    if line_done || byte == b'\r' || byte == b'\n' {
                        line_done |= line_length != 0;
                    } else if line_length < line.len() {
                        line[line_length] = byte;
                        line_length += 1;
                    }
                }
                total += count;
            }
            if !socket.may_recv() {
                break;
            }
        }
        let status = core::str::from_utf8(&line[..line_length]).unwrap_or("?");
        println!("  answer \"{}\", {} bytes in {} ms", status, total, ms_since(asked));
        self.sockets.get_mut::<tcp::Socket>(self.client).close();
        self.run_for(200)?;
        self.sockets.get_mut::<tcp::Socket>(self.client).abort();
        Ok(())
    }

    /// Answers whoever connects to [`HTTP_PORT`] with a short page, then closes.
    fn serve_http(&mut self) {
        let stats = self.device.stats();
        let requests = self.requests;
        let socket = self.sockets.get_mut::<tcp::Socket>(self.server);
        if !socket.is_open() {
            let _ = socket.listen(HTTP_PORT);
            return;
        }
        if !socket.can_recv() || !socket.can_send() {
            return;
        }
        let mut request = [0; 512];
        let length = socket.recv_slice(&mut request).unwrap_or(0);
        if !request[..length].windows(4).any(|w| w == b"\r\n\r\n") && !request[..length].starts_with(b"GET") {
            return;
        }
        let mut page = Writer::new();
        let _ = core::fmt::write(
            &mut page,
            format_args!(
                "Galaxy S4 GT-I9500, Exynos 5410, bare metal: BCM4335 over SDIO, WPA2 on the host, smoltcp.\n\
                 request {}; frames sent {}, received {}; pings answered {}\n",
                requests + 1,
                stats.sent,
                stats.received,
                stats.echo_requests
            ),
        );
        let mut head = Writer::new();
        let _ = core::fmt::write(
            &mut head,
            format_args!(
                "HTTP/1.0 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                page.length
            ),
        );
        let _ = socket.send_slice(head.bytes());
        let _ = socket.send_slice(page.bytes());
        socket.close();
        self.requests += 1;
        println!("  HTTP request {} answered", self.requests);
    }
}

/// A small text buffer for `core::fmt`.
struct Writer {
    buffer: [u8; 384],
    length: usize,
}

impl Writer {
    const fn new() -> Self {
        Self { buffer: [0; 384], length: 0 }
    }

    fn bytes(&self) -> &[u8] {
        &self.buffer[..self.length]
    }
}

impl core::fmt::Write for Writer {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        let end = self.length + text.len();
        let room = self.buffer.get_mut(self.length..end).ok_or(core::fmt::Error)?;
        room.copy_from_slice(text.as_bytes());
        self.length = end;
        Ok(())
    }
}

/// Runs the IP side on a joined chip until a key comes on the UART or the connection ends.
pub fn run(chip: &mut Bcm4335, supplicant: &mut Supplicant, own: [u8; 6], seed: u64, report: fn(Activity)) {
    let mut device = WifiDevice::new(chip, supplicant, report);
    let capabilities = device.capabilities();
    let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(own)));
    config.random_seed = seed;
    let interface = Interface::new(config, &mut device, now());

    let mut storage = [SocketStorage::EMPTY; SOCKETS];
    let mut sockets = SocketSet::new(&mut storage[..]);
    let dhcp = sockets.add(dhcpv4::Socket::new());
    let mut ping_rx_meta = [icmp::PacketMetadata::EMPTY; 4];
    let mut ping_rx = [0; 256];
    let mut ping_tx_meta = [icmp::PacketMetadata::EMPTY; 4];
    let mut ping_tx = [0; 256];
    let mut ping_socket = icmp::Socket::new(
        icmp::PacketBuffer::new(&mut ping_rx_meta[..], &mut ping_rx[..]),
        icmp::PacketBuffer::new(&mut ping_tx_meta[..], &mut ping_tx[..]),
    );
    let _ = ping_socket.bind(icmp::Endpoint::Ident(PING_ID));
    let ping = sockets.add(ping_socket);
    let (mut client_rx, mut client_tx) = ([0; 2048], [0; 256]);
    let client = sockets.add(tcp::Socket::new(
        tcp::SocketBuffer::new(&mut client_rx[..]),
        tcp::SocketBuffer::new(&mut client_tx[..]),
    ));
    let (mut server_rx, mut server_tx) = ([0; 1024], [0; 1024]);
    let mut server_socket =
        tcp::Socket::new(tcp::SocketBuffer::new(&mut server_rx[..]), tcp::SocketBuffer::new(&mut server_tx[..]));
    server_socket.set_timeout(Some(TCP_IDLE_TIMEOUT));
    let server = sockets.add(server_socket);

    let mut station = Station {
        device,
        interface,
        sockets,
        dhcp,
        ping,
        client,
        server,
        capabilities,
        gateway: None,
        address: None,
        requests: 0,
    };
    if let Err(error) = steps(&mut station) {
        println!("connection: {:?}", error);
    }
    let stats = station.device.stats();
    println!("device: {:?}", stats);
}

fn steps(station: &mut Station) -> Result<(), Error> {
    let begin = Mct::new().micros();
    let mut address = None;
    while address.is_none() && ms_since(begin) < DHCP_TIMEOUT_MS {
        address = station.poll()?;
    }
    let Some(address) = address else {
        println!("DHCP: no address in {} ms", DHCP_TIMEOUT_MS);
        return Ok(());
    };
    println!("DHCP: done in {} ms", ms_since(begin));
    if let Some(router) = station.gateway {
        println!("ping {} (router):", router);
        let answers = station.ping(router)?;
        println!("  {} of {} answered", answers, PINGS);
    }
    println!("ping {}:", PUBLIC_HOST);
    let answers = station.ping(PUBLIC_HOST)?;
    println!("  {} of {} answered", answers, PINGS);
    println!("GET http://{}/:", PUBLIC_WEB);
    station.fetch(PUBLIC_WEB)?;

    println!(
        "serving: ping {} or open http://{}/ ; any key on the UART stops",
        address, address
    );
    let uart = console::uart();
    let mut pings = station.device.stats().echo_requests;
    loop {
        station.poll()?;
        station.serve_http();
        let now = station.device.stats().echo_requests;
        if now != pings {
            pings = now;
            println!("  pings received: {}", pings);
        }
        if uart.try_read_byte().is_some() {
            println!("stopped");
            return Ok(());
        }
    }
}
