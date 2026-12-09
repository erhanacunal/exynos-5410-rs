//! The packets after the boot ROM, as `gpsd`'s packet manager sends them
//! (`glmesrd_packet_manager*.cpp`; docs/gps.md, "Packets"), and the RPCs inside them.
//!
//! Each packet has a sequence number; a reliable one ([`frame::FLAG_RELIABLE`]) also a reliable
//! number, counted apart, and is sent again until the other end acknowledges it. The chip
//! acknowledges every packet, reliable or not, by its sequence number ([`frame::FLAG_ACK`]),
//! not by its reliable number: the two part at the first unreliable packet. One reliable packet at a time here: `gpsd` sends several before
//! the acks, but the chip doesn't need it.
//!
//! A payload is a stream of RPCs (`glmesrd_transaction_builder.cpp`, Ghidra 0x20f688): the
//! arguments' length (11 bits) and a class (5 bits) in two bytes, the method, the arguments.

use super::Gps;
use super::frame::{self, Decoder, FLAG_ACK, FLAG_RELIABLE, Found, Header};
use crate::drivers::mct::Mct;

/// The longest payload sent here (`gpsd`'s longest: 765 bytes).
pub const PAYLOAD_MAX: usize = 1024;
/// How long an ack may take before a reliable packet is sent again.
pub const RESEND_MS: u64 = 300;
/// Sends of one reliable packet before giving up.
pub const TRIES: u32 = 5;

/// One RPC of a payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rpc<'a> {
    /// The class (0-31): the host's 0-6, the chip's 16-20 so far.
    pub class: u8,
    /// The method within the class.
    pub method: u8,
    /// The arguments, little-endian.
    pub args: &'a [u8],
}

/// The RPCs of a payload, in order; the rest, if it ends inside one, is dropped.
pub fn rpcs(mut payload: &[u8]) -> impl Iterator<Item = Rpc<'_>> {
    core::iter::from_fn(move || {
        let [low, class, method, rest @ ..] = payload else {
            return None;
        };
        let length = *low as usize | ((*class as usize & 0xC0) << 2) | ((*class as usize & 0x20) << 5);
        let args = rest.get(..length)?;
        payload = &rest[length..];
        Some(Rpc { class: class & 0x1F, method: *method, args })
    })
}

/// Writes an RPC at `out[at..]`; the length written, `None` if it doesn't fit or `args` is
/// longer than 11 bits.
pub fn put_rpc(out: &mut [u8], at: usize, class: u8, method: u8, args: &[u8]) -> Option<usize> {
    let n = args.len();
    if n >= 1 << 11 || class >= 32 {
        return None;
    }
    let room = out.get_mut(at..at + 3 + n)?;
    room[0] = n as u8;
    room[1] = class | ((n >> 2) & 0xC0) as u8 | ((n >> 5) & 0x20) as u8;
    room[2] = method;
    room[3..].copy_from_slice(args);
    Some(3 + n)
}

/// Why a send failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A reliable packet (its reliable number) not acknowledged after [`TRIES`] sends.
    NoAck(u8),
    /// A payload longer than [`PAYLOAD_MAX`].
    TooLong(usize),
}

/// What the link has counted.
#[derive(Clone, Copy, Debug, Default)]
pub struct Counts {
    /// Packets sent, acks and resends included.
    pub sent: u32,
    /// Reliable packets sent again.
    pub resent: u32,
    /// Packets received whole.
    pub received: u32,
    /// Packets dropped for their CRC.
    pub bad_crc: u32,
    /// Frames cut short, or headers that don't parse.
    pub broken: u32,
    /// Sequence numbers skipped by the chip: its packets lost.
    pub lost: u32,
    /// Fields the chip set in its packets that this side doesn't act on (lost, garbage, ...).
    pub complaints: u32,
}

/// Both directions' state over one [`Gps`] line.
pub struct Link {
    decoder: Decoder,
    seq: u8,
    reliable: u8,
    /// The sequence number of the reliable packet in flight (its last send).
    in_flight: Option<u8>,
    next_from_chip: Option<u8>,
    /// What has been counted so far.
    pub counts: Counts,
}

impl Default for Link {
    fn default() -> Self {
        Self::new()
    }
}

impl Link {
    /// A link for a chip just out of the boot ROM: both sides count from 0.
    pub const fn new() -> Self {
        Self {
            decoder: Decoder::new(),
            seq: 0,
            reliable: 0,
            in_flight: None,
            next_from_chip: None,
            counts: Counts { sent: 0, resent: 0, received: 0, bad_crc: 0, broken: 0, lost: 0, complaints: 0 },
        }
    }

    /// Reads what has come and hands each packet to `on_packet`; acknowledges the chip's
    /// reliable ones and takes its acks of ours.
    pub fn poll(&mut self, gps: &Gps, on_packet: &mut dyn FnMut(&Header)) {
        let mut chunk = [0u8; 64];
        loop {
            let n = gps.read(&mut chunk);
            if n == 0 {
                return;
            }
            for &byte in &chunk[..n] {
                let mut ack = None;
                match self.decoder.push(byte) {
                    None => {}
                    Some(Found::Packet(content)) => {
                        let Some(header) = Header::parse(content) else {
                            self.counts.broken += 1;
                            continue;
                        };
                        self.counts.received += 1;
                        if let Some(expected) = self.next_from_chip
                            && header.seq != expected
                        {
                            self.counts.lost += header.seq.wrapping_sub(expected) as u32;
                        }
                        self.next_from_chip = Some(header.seq.wrapping_add(1));
                        if let Some(acked) = header.fields[1]
                            && self.in_flight == Some(acked)
                        {
                            self.in_flight = None;
                        }
                        if header.fields[2..].iter().any(Option::is_some) {
                            self.counts.complaints += 1;
                        }
                        ack = header.fields[0].map(|_| header.seq);
                        on_packet(&header);
                    }
                    Some(Found::BadCrc(_)) => self.counts.bad_crc += 1,
                    Some(Found::Broken) => self.counts.broken += 1,
                }
                if let Some(number) = ack {
                    self.write(gps, FLAG_ACK, &[number], &[]);
                }
            }
        }
    }

    /// Sends `payload` unreliably.
    pub fn send(&mut self, gps: &Gps, payload: &[u8]) -> Result<(), Error> {
        if payload.len() > PAYLOAD_MAX {
            return Err(Error::TooLong(payload.len()));
        }
        self.write(gps, 0, &[], payload);
        Ok(())
    }

    /// Sends `payload` reliably and waits for its ack, handing what comes meanwhile to
    /// `on_packet`; sent again every [`RESEND_MS`].
    pub fn send_reliable(&mut self, gps: &Gps, payload: &[u8], on_packet: &mut dyn FnMut(&Header)) -> Result<(), Error> {
        if payload.len() > PAYLOAD_MAX {
            return Err(Error::TooLong(payload.len()));
        }
        let number = self.reliable;
        self.reliable = self.reliable.wrapping_add(1);
        let mct = Mct::new();
        for attempt in 0..TRIES {
            if attempt > 0 {
                self.counts.resent += 1;
            }
            // Sent again with a new sequence number and the same reliable number, as gpsd's
            // reliable manager does.
            self.in_flight = Some(self.seq);
            self.write(gps, FLAG_RELIABLE, &[number], payload);
            let begin = mct.micros();
            while mct.micros() - begin < RESEND_MS * 1000 {
                self.poll(gps, on_packet);
                if self.in_flight.is_none() {
                    return Ok(());
                }
            }
        }
        self.in_flight = None;
        Err(Error::NoAck(number))
    }

    /// One packet: the sequence number, `flags` with `fields` (in the flags' order), `payload`.
    fn write(&mut self, gps: &Gps, flags: u8, fields: &[u8], payload: &[u8]) {
        let mut content = [0u8; PAYLOAD_MAX + 8];
        content[0] = self.seq;
        content[1] = flags;
        content[2..2 + fields.len()].copy_from_slice(fields);
        let at = 2 + fields.len();
        content[at..at + payload.len()].copy_from_slice(payload);
        self.seq = self.seq.wrapping_add(1);
        let mut out = [0u8; 2 * (PAYLOAD_MAX + 8) + 8];
        if let Some(n) = frame::encode(&content[..at + payload.len()], &mut out) {
            gps.write(&out[..n]);
            self.counts.sent += 1;
        }
    }
}

