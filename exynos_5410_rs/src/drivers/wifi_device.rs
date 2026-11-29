//! Connects a joined [`Bcm4335`] to the `smoltcp` network stack, as its Ethernet device: the
//! 4412 crate's, without its host wake gating and its TCP statistics.
//!
//! Reading the device also serves the connection, so a key handshake from the access point gets
//! its answer as long as the stack is polled. `smoltcp` takes no error from a device, so a
//! failure stops the device, and [`failure`](WifiDevice::failure) tells what it was.

use smoltcp::phy::{self, Device, DeviceCapabilities, Medium};
use smoltcp::time::Instant;
use smoltcp::wire::{EthernetFrame, EthernetProtocol, Icmpv4Message, Icmpv4Packet, IpProtocol, Ipv4Packet};

use super::bcm4335::{Activity, Bcm4335, Error};
use crate::wpa::Supplicant;

/// Bytes of the longest Ethernet frame with the usual packet size, 1500 bytes.
const FRAME_MAX: usize = 1514;

/// What the device has done. Each count only grows.
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    /// Frames handed to the chip.
    pub sent: u32,
    /// Their bytes.
    pub sent_bytes: u64,
    /// Frames handed to the stack.
    pub received: u32,
    /// Their bytes.
    pub received_bytes: u64,
    /// Times the stack was told it cannot send, the firmware having no room.
    pub refused: u32,
    /// Pings addressed to this station alone (the stack answers them and does not count them).
    pub echo_requests: u32,
}

/// A joined chip as `smoltcp` sees it.
pub struct WifiDevice<'a> {
    chip: &'a mut Bcm4335,
    supplicant: &'a mut Supplicant,
    report: fn(Activity),
    received: [u8; FRAME_MAX],
    sent: [u8; FRAME_MAX],
    failure: Option<Error>,
    stats: Stats,
}

impl<'a> WifiDevice<'a> {
    /// Takes a chip that [`Bcm4335::connect`] has joined, and the handshake state that did it.
    /// `report` hears of what happens to the connection.
    pub const fn new(chip: &'a mut Bcm4335, supplicant: &'a mut Supplicant, report: fn(Activity)) -> Self {
        Self {
            chip,
            supplicant,
            report,
            received: [0; FRAME_MAX],
            sent: [0; FRAME_MAX],
            failure: None,
            stats: Stats {
                sent: 0,
                sent_bytes: 0,
                received: 0,
                received_bytes: 0,
                refused: 0,
                echo_requests: 0,
            },
        }
    }

    /// The chip, to ask it something. Its answers do not come through the stack, so a frame
    /// that comes meanwhile is lost.
    pub fn chip(&mut self) -> &mut Bcm4335 {
        self.chip
    }

    /// What it has done so far.
    pub const fn stats(&self) -> Stats {
        self.stats
    }

    /// What stopped the device, if anything has. It does nothing more after that.
    pub const fn failure(&self) -> Option<Error> {
        self.failure
    }
}

/// Whether a frame is a ping sent to this station alone.
fn is_echo_request(frame: &[u8]) -> bool {
    let Ok(ethernet) = EthernetFrame::new_checked(frame) else {
        return false;
    };
    if ethernet.ethertype() != EthernetProtocol::Ipv4 || !ethernet.dst_addr().is_unicast() {
        return false;
    }
    let Ok(ip) = Ipv4Packet::new_checked(ethernet.payload()) else {
        return false;
    };
    ip.next_header() == IpProtocol::Icmp
        && Icmpv4Packet::new_checked(ip.payload()).is_ok_and(|icmp| icmp.msg_type() == Icmpv4Message::EchoRequest)
}

/// Lets `smoltcp` read a frame.
pub struct RxToken<'a> {
    frame: &'a [u8],
}

impl phy::RxToken for RxToken<'_> {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&[u8]) -> R,
    {
        f(self.frame)
    }
}

/// Lets `smoltcp` write a frame.
pub struct TxToken<'a> {
    chip: &'a mut Bcm4335,
    buffer: &'a mut [u8; FRAME_MAX],
    failure: &'a mut Option<Error>,
    stats: &'a mut Stats,
}

impl phy::TxToken for TxToken<'_> {
    fn consume<R, F>(self, length: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        // The stack asks for no more than `capabilities` allows.
        let frame = &mut self.buffer[..length];
        let result = f(frame);
        if let Err(error) = self.chip.send_ethernet(frame) {
            *self.failure = Some(error);
        }
        self.stats.sent += 1;
        self.stats.sent_bytes += length as u64;
        result
    }
}

impl Device for WifiDevice<'_> {
    type RxToken<'a>
        = RxToken<'a>
    where
        Self: 'a;
    type TxToken<'a>
        = TxToken<'a>
    where
        Self: 'a;

    fn receive(&mut self, _timestamp: Instant) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        if self.failure.is_some() {
            return None;
        }
        let length = match self.chip.poll(self.supplicant, &mut self.received, self.report) {
            Ok(Some(length)) => length,
            Ok(None) => return None,
            Err(error) => {
                self.failure = Some(error);
                return None;
            }
        };
        let frame = &self.received[..length];
        self.stats.received += 1;
        self.stats.received_bytes += length as u64;
        if is_echo_request(frame) {
            self.stats.echo_requests += 1;
        }
        let transmit = TxToken {
            chip: self.chip,
            buffer: &mut self.sent,
            failure: &mut self.failure,
            stats: &mut self.stats,
        };
        Some((RxToken { frame }, transmit))
    }

    fn transmit(&mut self, _timestamp: Instant) -> Option<Self::TxToken<'_>> {
        // Without room in the firmware, sending would wait for it and drop what comes meanwhile,
        // such as the acknowledgements of what is being sent; saying no keeps the stack reading,
        // and each frame read updates the room.
        if self.failure.is_some() {
            return None;
        }
        if !self.chip.can_send() {
            self.stats.refused += 1;
            return None;
        }
        Some(TxToken {
            chip: self.chip,
            buffer: &mut self.sent,
            failure: &mut self.failure,
            stats: &mut self.stats,
        })
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let mut capabilities = DeviceCapabilities::default();
        capabilities.medium = Medium::Ethernet;
        capabilities.max_transmission_unit = FRAME_MAX;
        // No `max_burst_size`: `smoltcp` would shrink every TCP window to that many frames.
        capabilities
    }
}
