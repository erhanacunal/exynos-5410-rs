//! The packets that follow the boot ROM, as `gpsd`'s packet manager frames them
//! (`glmesrd_packet_manager.cpp`; `docs/gps.md`, "Packets"):
//!
//! ```text
//! E0 00 | seq | flags | fields | payload | crc | E0 01
//! ```
//!
//! Inside a frame `E0 02` stands for 0xE0, `E0 03` and `E0 04` for the XON and XOFF characters
//! (0x11, 0x13): both ends escape them even with hardware flow control, and the chip drops a
//! packet with them bare (it never acknowledges it). `E0 00` starts
//! a frame anywhere. `crc` is [`crc8`] of `seq` to the end of the payload, its nibbles swapped.

/// The escape byte.
pub const ESCAPE: u8 = 0xE0;
/// After [`ESCAPE`]: a frame starts.
pub const START: u8 = 0x00;
/// After [`ESCAPE`]: the frame ends.
pub const END: u8 = 0x01;
/// After [`ESCAPE`]: the byte 0xE0.
pub const LITERAL_ESCAPE: u8 = 0x02;
/// After [`ESCAPE`]: the XON character, 0x11.
pub const LITERAL_XON: u8 = 0x03;
/// After [`ESCAPE`]: the XOFF character, 0x13.
pub const LITERAL_XOFF: u8 = 0x04;
/// XON and XOFF.
pub const XON: u8 = 0x11;
/// See [`XON`].
pub const XOFF: u8 = 0x13;
/// The longest frame content (`seq` to `crc`) `gpsd` takes.
pub const MAX: usize = 4096;

/// `flags` bit: a reliable packet; its reliable number follows (counted apart from the
/// sequence numbers), which the other end acknowledges.
pub const FLAG_RELIABLE: u8 = 1 << 0;
/// `flags` bit: the sequence number acknowledged follows (of any packet, reliable or not).
pub const FLAG_ACK: u8 = 1 << 1;
/// `flags` bit: the last valid reliable sequence number follows (a wrong one was seen).
pub const FLAG_WRONG_RELIABLE: u8 = 1 << 2;
/// `flags` bit: the number of messages the chip lost follows.
pub const FLAG_LOST: u8 = 1 << 3;
/// `flags` bit: the number of garbage bytes the chip saw follows.
pub const FLAG_GARBAGE: u8 = 1 << 4;

/// CRC-8 as `gpsd` computes it (table at Ghidra 0x360b40): polynomial 0x4D, most significant
/// bit first, from `crc`.
pub const fn crc8(mut crc: u8, bytes: &[u8]) -> u8 {
    let mut i = 0;
    while i < bytes.len() {
        crc ^= bytes[i];
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x4D } else { crc << 1 };
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// What [`Decoder::push`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Found<'a> {
    /// A frame whose CRC matched: `seq` to the end of the payload, unescaped.
    Packet(&'a [u8]),
    /// A frame whose CRC did not match, its length.
    BadCrc(usize),
    /// A frame too long, or an escape not known.
    Broken,
}

/// Reads frames out of the bytes as they come (`gpsd`'s receive, Ghidra 0x2b6030).
pub struct Decoder {
    state: State,
    buffer: [u8; MAX],
    length: usize,
    /// Bytes outside any frame so far.
    pub garbage: usize,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Outside,
    Escape,
    Inside,
    InsideEscape,
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder {
    /// Outside any frame.
    pub const fn new() -> Self {
        Self { state: State::Outside, buffer: [0; MAX], length: 0, garbage: 0 }
    }

    /// Takes the next byte; a frame when it ends.
    pub fn push(&mut self, byte: u8) -> Option<Found<'_>> {
        match self.state {
            State::Outside => {
                if byte == ESCAPE {
                    self.state = State::Escape;
                } else {
                    self.garbage += 1;
                }
            }
            State::Escape => match byte {
                START => {
                    self.state = State::Inside;
                    self.length = 0;
                }
                ESCAPE => {}
                _ => {
                    self.garbage += 2;
                    self.state = State::Outside;
                }
            },
            State::Inside => {
                if byte == ESCAPE {
                    self.state = State::InsideEscape;
                } else {
                    return self.keep(byte);
                }
            }
            State::InsideEscape => match byte {
                END => {
                    self.state = State::Outside;
                    return Some(self.finish());
                }
                LITERAL_ESCAPE | LITERAL_XON | LITERAL_XOFF => {
                    self.state = State::Inside;
                    return self.keep(match byte {
                        LITERAL_ESCAPE => ESCAPE,
                        LITERAL_XON => XON,
                        _ => XOFF,
                    });
                }
                START => {
                    self.state = State::Inside;
                    self.length = 0;
                }
                _ => {
                    self.state = State::Outside;
                    return Some(Found::Broken);
                }
            },
        }
        None
    }

    fn keep(&mut self, byte: u8) -> Option<Found<'_>> {
        if self.length == MAX {
            self.state = State::Outside;
            return Some(Found::Broken);
        }
        self.buffer[self.length] = byte;
        self.length += 1;
        None
    }

    fn finish(&mut self) -> Found<'_> {
        if self.length < 3 {
            return Found::Broken;
        }
        let content = &self.buffer[..self.length - 1];
        let crc = crc8(0, content);
        if self.buffer[self.length - 1] == crc.rotate_left(4) { Found::Packet(content) } else { Found::BadCrc(self.length) }
    }
}

/// A packet's header: its sequence number, flags and the fields they announce, in the order of
/// [`FLAG_RELIABLE`]..[`FLAG_GARBAGE`]; the payload after them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header<'a> {
    /// The sender's sequence number.
    pub seq: u8,
    /// The flags.
    pub flags: u8,
    /// Each flag's byte, where its bit is set.
    pub fields: [Option<u8>; 5],
    /// What follows.
    pub payload: &'a [u8],
}

impl<'a> Header<'a> {
    /// Splits a packet from [`Found::Packet`]; `None` if it is shorter than its flags say or
    /// has flags not known.
    pub fn parse(packet: &'a [u8]) -> Option<Self> {
        let (&seq, rest) = packet.split_first()?;
        let (&flags, mut rest) = rest.split_first()?;
        if flags & !0x1F != 0 {
            return None;
        }
        let mut fields = [None; 5];
        for (bit, field) in fields.iter_mut().enumerate() {
            if flags & (1 << bit) != 0 {
                let (&value, more) = rest.split_first()?;
                *field = Some(value);
                rest = more;
            }
        }
        Some(Self { seq, flags, fields, payload: rest })
    }
}

/// Writes one frame of `content` (`seq` to the end of the payload) into `out`; returns its
/// length, or `None` if `out` is too short.
pub fn encode(content: &[u8], out: &mut [u8]) -> Option<usize> {
    let mut n = 0;
    let mut put = |byte: u8, out: &mut [u8]| -> Option<()> {
        *out.get_mut(n)? = byte;
        n += 1;
        Some(())
    };
    put(ESCAPE, out)?;
    put(START, out)?;
    let crc = crc8(0, content).rotate_left(4);
    for &byte in content.iter().chain(core::iter::once(&crc)) {
        let literal = match byte {
            ESCAPE => Some(LITERAL_ESCAPE),
            XON => Some(LITERAL_XON),
            XOFF => Some(LITERAL_XOFF),
            _ => None,
        };
        if let Some(literal) = literal {
            put(ESCAPE, out)?;
            put(literal, out)?;
        } else {
            put(byte, out)?;
        }
    }
    put(ESCAPE, out)?;
    put(END, out)?;
    Some(n)
}
