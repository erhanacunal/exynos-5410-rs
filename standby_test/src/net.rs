//! Standby with WiFi running: join the network ([`wifi::join`]), take a DHCP lease and answer
//! pings (smoltcp), and on a short press of the power key go into standby with the chip held in
//! reset, then join again. Each round prints how long the join and the lease took.

use exynos_5410_rs::drivers::bcm4335::{self, Activity};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu;
use exynos_5410_rs::drivers::rtc::Rtc;
use exynos_5410_rs::drivers::wifi_device::WifiDevice;
use exynos_5410_rs::input::Input;
use exynos_5410_rs::standby::{PowerButton, Press, Screen};
use exynos_5410_rs::wifi;
use exynos_5410_rs::{console, cpufreq, println};
use smoltcp::iface::{Config, Interface, SocketSet, SocketStorage};
use smoltcp::phy::Device;
use smoltcp::socket::dhcpv4;
use smoltcp::time::Instant;
use smoltcp::wire::{EthernetAddress, HardwareAddress, IpCidr};

static FIRMWARE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bcmdhd_sta.bin"));
static NVRAM: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/nvram_net.txt"));
static NETWORK: &str = include_str!(concat!(env!("OUT_DIR"), "/network.txt"));

const DHCP_TIMEOUT_MS: u64 = 15_000;

fn now() -> Instant {
    Instant::from_micros(Mct::new().micros() as i64)
}

fn report(activity: Activity) {
    if !matches!(activity, Activity::Event(_)) {
        println!("WiFi {:?}", activity);
    }
}

/// What ended a round on the network.
enum End {
    Standby,
    Failed,
}

/// Joins, takes a lease, and serves until a short press of the power key, which goes into
/// standby (WiFi off); then joins again, for ever. Returns if WiFi cannot come up.
pub fn session(rtc: Rtc, mct: Mct, button: &mut PowerButton, screen: Screen, input: &mut Input) {
    let Some((ssid, passphrase)) = wifi::parse_network(NETWORK) else {
        println!("no network: build with firmware/wifi/network.txt");
        return;
    };
    if FIRMWARE.is_empty() || NVRAM.is_empty() {
        println!("no firmware: build with firmware/wifi/");
        return;
    }
    let mut round = 0u32;
    loop {
        round += 1;
        println!("WiFi round {}: joining \"{}\"", round, ssid);
        let joined = match wifi::join(FIRMWARE, NVRAM, ssid, passphrase, report) {
            Ok(joined) => joined,
            Err(error) => {
                println!("WiFi join FAILED: {:?}", error);
                return;
            }
        };
        println!(
            "WiFi joined in {} ms: SDIO {} MHz, channel {}, {} dBm",
            joined.took_us / 1000,
            joined.sdio_hz / 1_000_000,
            joined.bss.channel,
            joined.bss.rssi
        );
        match serve(joined, mct, button, input) {
            End::Failed => return,
            End::Standby => {
                crate::standby_once(rtc, mct, button, screen, input, None);
            }
        }
    }
}

fn serve(joined: wifi::Joined, mct: Mct, button: &mut PowerButton, input: &mut Input) -> End {
    let wifi::Joined { mut chip, mut supplicant, mac, seed, .. } = joined;
    let mut device = WifiDevice::new(&mut chip, &mut supplicant, report);
    let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(mac)));
    config.random_seed = seed;
    let _ = device.capabilities();
    let mut interface = Interface::new(config, &mut device, now());
    let mut storage = [SocketStorage::EMPTY; 1];
    let mut sockets = SocketSet::new(&mut storage[..]);
    let dhcp = sockets.add(dhcpv4::Socket::new());

    let asked = mct.micros();
    let mut leased = false;
    let mut last_echo = 0;
    loop {
        interface.poll(now(), &mut device, &mut sockets);
        if let Some(failure) = device.failure() {
            println!("WiFi FAILED: {:?}", failure);
            bcm4335::power_off();
            return End::Failed;
        }
        if let Some(dhcpv4::Event::Configured(lease)) = sockets.get_mut::<dhcpv4::Socket>(dhcp).poll() {
            interface.update_ip_addrs(|addresses| {
                addresses.clear();
                let _ = addresses.push(IpCidr::Ipv4(lease.address));
            });
            if let Some(router) = lease.router {
                let _ = interface.routes_mut().add_default_ipv4_route(router);
            }
            println!(
                "DHCP: {} in {} ms; ping it, then press the power key",
                lease.address,
                (mct.micros() - asked) / 1000
            );
            leased = true;
        }
        if !leased && (mct.micros() - asked) / 1000 > DHCP_TIMEOUT_MS {
            println!("DHCP: no lease in {} s", DHCP_TIMEOUT_MS / 1000);
            leased = true;
        }
        let echoes = device.stats().echo_requests;
        if echoes != last_echo {
            println!("pings answered: {}", echoes);
            last_echo = echoes;
        }
        while input.poll().is_some() {}
        if let Some(byte) = console::uart().try_read_byte() {
            match byte {
                b'r' | b'd' => {
                    if cpufreq::voltage_scaling() {
                        let _ = cpufreq::disable_voltage_scaling();
                    }
                    console::flush();
                    pmu::restart(if byte == b'r' { pmu::BootMode::Normal } else { pmu::BootMode::Download });
                }
                b's' => println!("WiFi {:?}", device.stats()),
                _ => {}
            }
        }
        match button.poll(mct) {
            Some(Press::Short) => return End::Standby,
            Some(Press::Long) => {
                println!("Long press: power off");
                console::flush();
                pmu::power_off();
            }
            None => {}
        }
    }
}
