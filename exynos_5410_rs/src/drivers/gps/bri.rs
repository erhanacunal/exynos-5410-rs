//! The BCM47521's boot ROM interface ("BRI"), as `gpsd`'s `GlMeSrdAsicinit` speaks it
//! (`glmesrd_asicinit.cpp`; `docs/gps.md`, "Start-up"): autobaud, hardware flow control, the
//! hardware version, the ROM patch block by block (each checked by the CRC and the byte sum the
//! chip returns), then out of the ROM.
//!
//! Commands start `FE` (or `FF`) `00 FD` and end `FC`; answers are 10 bytes,
//! `FE 00 FD cmd sub b0 b1 b2 b3 FC` (Ghidra 0x22c78c). A patch block goes as chunks of up to
//! 255 words, `FE words FD 61 17 DE C0 addr_lo addr_hi`, the words, `FC` (0x22c0cc). No byte is
//! escaped: software flow control is not programmed.

use super::Gps;
use super::frame::crc8;
use crate::drivers::mct::Mct;

/// `Bri_SendAutobaud`: the boot ROM takes the baud rate from these.
pub const AUTOBAUD: [u8; 16] = [0x80; 16];
/// `Bri_ProgramHwFlowControl(1, 0x33, 0x0E, 0x10)`; answered with the same four bytes.
pub const HW_FLOW_CONTROL: [u8; 10] = [0xFE, 0x00, 0xFD, 0x21, 0x00, 0x01, 0x33, 0x0E, 0x10, 0xFC];
/// `Bri_RequestHwVersion`.
pub const HW_VERSION: [u8; 6] = [0xFF, 0x00, 0xFD, 0x00, 0x00, 0xFC];
/// `Bri_GetOutOfLegacy`: out of the boot ROM, into the patched firmware.
pub const LEAVE: [u8; 10] = [0xFE, 0x00, 0xFD, 0x00, 0x00, 0x55, 0xAA, 0x00, 0xFF, 0xFC];
/// The GT-I9500's chip's version (`gpsd` takes it; with the 47521 RF type it is "47521_A0",
/// whose patch "jumps to ROM").
pub const HW_VERSION_I9500: u32 = 0x3002_0005;

/// What `gpsd` sends as one block and checks (the patch loader's 0x1000).
const BLOCK: usize = 0x1000;
/// The most one chunk of a block carries: 255 words.
const CHUNK: usize = 0x3FC;

/// An answer: `FE 00 FD cmd sub b0 b1 b2 b3 FC`.
pub type Answer = [u8; 10];

/// What went wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// No answer to the command with this byte (the `cmd` of the answer awaited).
    NoAnswer(u8),
    /// An answer, not the one awaited.
    Unexpected(Answer),
    /// The flow control's answer differs from what was set.
    FlowControl([u8; 4]),
    /// The bank switched to is not the one asked for: (asked, answered).
    Bank(u8, u8),
    /// A block came back different: its address, (sum, CRC) sent and answered.
    Block(u16, (u32, u8), (u32, u8)),
    /// The patch file is not one `tools/gps_patch.py` writes.
    BadPatch,
}

/// A ROM patch as `tools/gps_patch.py` writes it: "GPSPATCH", the segment count, then each
/// segment: bank, 3 zero bytes, address, size (both 4 bytes LE), its bytes.
#[derive(Clone, Copy, Debug)]
pub struct Patch<'a> {
    count: usize,
    body: &'a [u8],
}

/// One segment of a [`Patch`]: bytes for an address in a bank.
#[derive(Clone, Copy, Debug)]
pub struct Segment<'a> {
    /// The bank.
    pub bank: u8,
    /// The address in the bank's window.
    pub address: u16,
    /// The bytes.
    pub data: &'a [u8],
}

impl<'a> Patch<'a> {
    /// Checks `bytes` through; `None` unless every segment is whole and nothing follows.
    pub fn parse(bytes: &'a [u8]) -> Option<Self> {
        let rest = bytes.strip_prefix(b"GPSPATCH")?;
        let count = u32::from_le_bytes(rest.get(..4)?.try_into().ok()?) as usize;
        let patch = Self { count, body: &rest[4..] };
        let mut length = 0;
        let mut segments = patch.segments();
        for _ in 0..count {
            let segment = segments.next()?;
            length += 12 + segment.data.len();
        }
        (length == patch.body.len()).then_some(patch)
    }

    /// Its segments, in order.
    pub fn segments(&self) -> impl Iterator<Item = Segment<'a>> + 'a {
        let mut rest = self.body;
        let mut left = self.count;
        core::iter::from_fn(move || {
            if left == 0 || rest.len() < 12 {
                return None;
            }
            let address = u32::from_le_bytes(rest[4..8].try_into().ok()?);
            let size = u32::from_le_bytes(rest[8..12].try_into().ok()?) as usize;
            let segment = Segment { bank: rest[0], address: u16::try_from(address).ok()?, data: rest.get(12..12 + size)? };
            rest = &rest[12 + size..];
            left -= 1;
            Some(segment)
        })
    }

    /// The bytes of every segment together.
    pub fn size(&self) -> usize {
        self.segments().map(|segment| segment.data.len()).sum()
    }
}

/// What [`Gps::load_patch`] did.
#[derive(Clone, Copy, Debug, Default)]
pub struct Loaded {
    /// Blocks sent and checked.
    pub blocks: u32,
    /// Blocks sent again after a wrong or missing check.
    pub retries: u32,
    /// Bytes of the patch.
    pub bytes: u32,
}

impl Gps {
    /// Waits up to `timeout_ms` for an answer; bytes before its `FE` are dropped.
    pub fn bri_answer(&self, timeout_ms: u64) -> Option<Answer> {
        let mct = Mct::new();
        let mut answer = [0u8; 10];
        let mut count = 0;
        let begin = mct.micros();
        while mct.micros() - begin < timeout_ms * 1000 {
            let mut byte = [0u8];
            if self.read(&mut byte) == 0 {
                continue;
            }
            if count == 0 && byte[0] != 0xFE {
                continue;
            }
            answer[count] = byte[0];
            count += 1;
            if count == answer.len() {
                return Some(answer);
            }
        }
        None
    }

    /// Waits for the answer to command `cmd`, skipping others.
    fn bri_await(&self, cmd: u8, timeout_ms: u64) -> Result<Answer, Error> {
        let answer = self.bri_answer(timeout_ms).ok_or(Error::NoAnswer(cmd))?;
        if answer[..3] != [0xFE, 0x00, 0xFD] || answer[9] != 0xFC || answer[3] != cmd {
            return Err(Error::Unexpected(answer));
        }
        Ok(answer)
    }

    /// Sends [`AUTOBAUD`] and waits until it has left.
    pub fn autobaud(&self) {
        self.write(&AUTOBAUD);
        self.uart().flush();
    }

    /// Autobaud, then [`HW_FLOW_CONTROL`], as `gpsd` starts (`bri_wait4flowcontrol`): its
    /// answer must repeat the four bytes. The chip must be in its boot ROM (after
    /// [`Gps::restart`]).
    pub fn bri_flow_control(&self) -> Result<(), Error> {
        self.uart().reset_fifos();
        self.autobaud();
        Mct::new().delay_ms(5);
        self.write(&HW_FLOW_CONTROL);
        let answer = self.bri_await(0x21, 300)?;
        let echo = [answer[5], answer[6], answer[7], answer[8]];
        if answer[4] != 0 || echo != [0x01, 0x33, 0x0E, 0x10] {
            return Err(Error::FlowControl(echo));
        }
        Ok(())
    }

    /// The hardware version ([`HW_VERSION`]): answer `cmd` 0, `sub` 0, the version little-endian.
    pub fn hw_version(&self) -> Result<u32, Error> {
        self.write(&HW_VERSION);
        let answer = self.bri_await(0x00, 200)?;
        Ok(u32::from_le_bytes([answer[5], answer[6], answer[7], answer[8]]))
    }

    /// Switches the patch's bank and checks it (`Bri_EswLoadChangeBankAndRequestCheck`).
    pub fn bri_bank(&self, bank: u8) -> Result<(), Error> {
        self.write(&[0xFE, 0x00, 0xFD, 0x61, 0x16, bank, 0x00, 0x00, 0x00, 0xFC]);
        self.write(&[0xFF, 0x00, 0xFD, 0x1F, 0x94, 0xFC]);
        let answer = self.bri_await(0x1F, 500)?;
        if answer[4] != 0x94 {
            return Err(Error::Unexpected(answer));
        }
        if answer[5] != bank {
            return Err(Error::Bank(bank, answer[5]));
        }
        Ok(())
    }

    /// Writes `bytes` at `address` (`Bri_EswLoadBlockAndRequestCrc`): chunks of up to 255 words;
    /// a length not a multiple of 4 ends with the last 4 bytes written again as one word; then
    /// the chip's sum and CRC of the block, compared.
    pub fn bri_write_block(&self, address: u16, bytes: &[u8]) -> Result<(), Error> {
        let mut at = 0;
        while at < bytes.len() {
            let left = bytes.len() - at;
            let (chunk, tail) = if left > CHUNK { (CHUNK, 0) } else { (left & !3, left & 3) };
            if chunk > 0 {
                self.bri_chunk(address.wrapping_add(at as u16), &bytes[at..at + chunk]);
                at += chunk;
            }
            if tail != 0 {
                let last = bytes.len() - 4;
                self.bri_chunk(address.wrapping_add(last as u16), &bytes[last..]);
                at = bytes.len();
            }
        }
        let length = bytes.len() as u16;
        let [address_lo, address_hi] = address.to_le_bytes();
        let [length_lo, length_hi] = length.to_le_bytes();
        self.write(&[0xFE, 0x00, 0xFD, 0x21, 0x18, address_lo, address_hi, length_lo, length_hi, 0xFC]);
        let answer = self.bri_await(0x2F, 1500)?;
        if answer[4] != 0x15 {
            return Err(Error::Unexpected(answer));
        }
        let sent = (bytes.iter().map(|&b| u32::from(b)).sum::<u32>() & 0xFF_FFFF, crc8(0, bytes));
        let got = (u32::from_le_bytes([answer[5], answer[6], answer[7], 0]), answer[8]);
        if sent != got {
            return Err(Error::Block(address, sent, got));
        }
        Ok(())
    }

    fn bri_chunk(&self, address: u16, words: &[u8]) {
        let [lo, hi] = address.to_le_bytes();
        self.write(&[0xFE, (words.len() / 4) as u8, 0xFD, 0x61, 0x17, 0xDE, 0xC0, lo, hi]);
        self.write(words);
        self.write(&[0xFC]);
    }

    /// Loads `patch` as `gpsd` does: the first segment's bank, then each segment in blocks of
    /// 0x1000 (one 4 bytes short if a remainder under 4 would follow), the bank switched where
    /// it changes; a block whose check fails is sent again, up to 4 times.
    pub fn load_patch(&self, patch: &Patch) -> Result<Loaded, Error> {
        let mut loaded = Loaded::default();
        let mut bank = None;
        for segment in patch.segments() {
            if bank != Some(segment.bank) {
                self.bri_bank(segment.bank)?;
                bank = Some(segment.bank);
            }
            let mut at = 0;
            while at < segment.data.len() {
                let left = segment.data.len() - at;
                let size = if left > BLOCK && left - BLOCK < 4 { BLOCK - 4 } else { left.min(BLOCK) };
                let block = &segment.data[at..at + size];
                let address = segment.address.wrapping_add(at as u16);
                let mut trial = 0;
                loop {
                    match self.bri_write_block(address, block) {
                        Ok(()) => break,
                        Err(error) if trial == 4 => return Err(error),
                        Err(_) => {
                            trial += 1;
                            loaded.retries += 1;
                        }
                    }
                }
                loaded.blocks += 1;
                at += size;
            }
            loaded.bytes += segment.data.len() as u32;
        }
        Ok(loaded)
    }

    /// Out of the boot ROM ([`LEAVE`]): the patched firmware runs and speaks in frames
    /// ([`super::frame`]).
    pub fn bri_leave(&self) {
        self.write(&LEAVE);
        self.uart().flush();
    }
}
