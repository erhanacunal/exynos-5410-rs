//! WiFi from nothing to a joined network: the BCM4335 powered and its firmware started
//! ([`bcm4335`]), a scan for the network, and a WPA2-PSK join with the handshake on this side
//! ([`wpa`]). What comes after, an IP stack, is the caller's: [`WifiDevice`] gives the joined
//! chip to `smoltcp`.
//!
//! [`WifiDevice`]: crate::drivers::wifi_device::WifiDevice

use crate::crypto;
use crate::drivers::bcm4335::{self, Activity, Bcm4335, Bss, Error};
use crate::drivers::dw_mmc::DwMmc;
use crate::drivers::mct::Mct;
use crate::wpa::Supplicant;

/// The card clocks tried, fastest first, with whether each needs EPLL: as `wifi_test`
/// measured them.
const RATES: [(u32, bool); 2] = [(50_000_000, true), (12_000_000, false)];
const EPLL_INTO_HOST_HZ: u32 = 100_000_000;
const SCAN_TIMEOUT_MS: u64 = 15_000;
const JOIN_TIMEOUT_MS: u64 = 10_000;
/// The longest RSN element kept from the scan.
const RSN_MAX: usize = 64;

/// A joined network.
pub struct Joined {
    /// The chip, its firmware running and joined.
    pub chip: Bcm4335,
    /// The handshake's state, which serves the access point's later key messages.
    pub supplicant: Supplicant,
    /// The chip's MAC address.
    pub mac: [u8; 6],
    /// The access point joined.
    pub bss: Bss,
    /// The SDIO clock the firmware was loaded at, in Hz.
    pub sdio_hz: u32,
    /// 64 bits of the join's random nonce, for seeding the IP stack.
    pub seed: u64,
    /// How long it took from power-on, in microseconds.
    pub took_us: u64,
}

/// Why [`join`] did not join. The chip is held in reset again in every case.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JoinError {
    /// The firmware did not start at any clock: the last attempt's error.
    Start(Error),
    /// The MAC address could not be read.
    Mac(Error),
    /// The scan failed.
    Scan(Error),
    /// The network was not in the scan.
    NotFound,
    /// The access point asks for what [`Supplicant`] cannot do.
    Unsupported,
    /// The join or its handshake failed.
    Join(Error),
}

/// A network's name and passphrase from a `wifi.txt`: `ssid=` and `password=` lines (`#`
/// comments), or the two on two lines. `None` without both, or with a passphrase that is not
/// 8 to 63 characters.
pub fn parse_network(text: &str) -> Option<(&str, &str)> {
    let lines = || text.lines().map(str::trim).filter(|line| !line.is_empty() && !line.starts_with('#'));
    let keyed = |key: &str| lines().find_map(|line| line.strip_prefix(key).map(str::trim));
    let (ssid, passphrase) = match (keyed("ssid="), keyed("password=")) {
        (Some(ssid), Some(passphrase)) => (ssid, passphrase),
        _ => {
            let mut plain = lines();
            (plain.next()?, plain.next()?)
        }
    };
    (!ssid.is_empty() && (8..=63).contains(&passphrase.len())).then_some((ssid, passphrase))
}

/// Powers the chip and starts `firmware` with `nvram`, at the fastest clock that loads it.
pub fn start_chip(firmware: &[u8], nvram: &[u8]) -> Result<(Bcm4335, u32), Error> {
    let mut last = None;
    for (hz, from_epll) in RATES {
        let host = if from_epll { DwMmc::wifi().with_epll(EPLL_INTO_HOST_HZ) } else { DwMmc::wifi() };
        bcm4335::power_off();
        Mct::new().delay_ms(50);
        bcm4335::power_on();
        let started = Bcm4335::start(host, hz, true).and_then(|(mut chip, _)| {
            chip.attach()?;
            chip.load_firmware(firmware, nvram)?;
            chip.start_firmware()?;
            Ok(chip)
        });
        match started {
            Ok(chip) => return Ok((chip, hz)),
            Err(error) => last = Some(error),
        }
    }
    bcm4335::power_off();
    Err(last.expect("RATES is not empty"))
}

/// The strongest access point named `ssid` in a scan, with its RSN element.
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

/// Powers the chip, starts its firmware ([`start_chip`]), finds `ssid` and joins it with WPA2-PSK
/// and `passphrase`. `report` hears of what happens during the join. About 6 s, most of it
/// the scan.
pub fn join(
    firmware: &[u8],
    nvram: &[u8],
    ssid: &str,
    passphrase: &str,
    report: fn(Activity),
) -> Result<Joined, JoinError> {
    let mct = Mct::new();
    let begin = mct.micros();
    let (mut chip, sdio_hz) = start_chip(firmware, nvram).map_err(JoinError::Start)?;
    let result = join_started(&mut chip, ssid, passphrase, report);
    match result {
        Ok((supplicant, mac, bss, seed)) => {
            Ok(Joined { chip, supplicant, mac, bss, sdio_hz, seed, took_us: mct.micros() - begin })
        }
        Err(error) => {
            bcm4335::power_off();
            Err(error)
        }
    }
}

fn join_started(
    chip: &mut Bcm4335,
    ssid: &str,
    passphrase: &str,
    report: fn(Activity),
) -> Result<(Supplicant, [u8; 6], Bss, u64), JoinError> {
    let mac = chip.mac_address().map_err(JoinError::Mac)?;
    let (bss, rsn, rsn_length) = find_network(chip, ssid).map_err(JoinError::Scan)?.ok_or(JoinError::NotFound)?;
    let key = crypto::wpa_key(passphrase.as_bytes(), ssid.as_bytes());
    let pool = crypto::Hmac::new(&mac).sign(&[
        &Mct::new().micros().to_le_bytes(),
        &bss.rssi.to_le_bytes(),
        &rsn[..rsn_length],
        &chip.frames_read().to_le_bytes(),
    ]);
    let mut nonce = [0; 32];
    crypto::prf(&pool, b"Init Counter", &Mct::new().micros().to_le_bytes(), &mut nonce);
    let mut supplicant =
        Supplicant::new(key, mac, bss.bssid, &rsn[..rsn_length], nonce).ok_or(JoinError::Unsupported)?;
    chip.connect(ssid.as_bytes(), &mut supplicant, JOIN_TIMEOUT_MS, report).map_err(JoinError::Join)?;
    let seed = u64::from_le_bytes([nonce[0], nonce[1], nonce[2], nonce[3], nonce[4], nonce[5], nonce[6], nonce[7]]);
    Ok((supplicant, mac, bss, seed))
}
