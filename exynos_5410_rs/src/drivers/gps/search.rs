//! Searches for satellites, as `gpsd` asks the chip for them (docs/gps.md, "Searching").
//!
//! The host gives the chip a satellite to search into a slot ([`search`], RPC 6.0); the chip
//! searches its slots one after another, about 200 ms each, telling each start and end
//! ([`Event`], 18.0), and once a second which slots are done (18.1, [`done_slots`]), which the
//! host frees ([`free`], 6.5) and fills again.

use super::link::Rpc;

/// RPC classes and methods seen.
pub mod rpc {
    /// Host: a satellite into a search slot; arguments [`super::search`]'s.
    pub const SEARCH: (u8, u8) = (6, 0);
    /// Host: a search slot freed; its number.
    pub const FREE: (u8, u8) = (6, 5);
    /// Host: stop (the last thing `gpsd` sends before powering the chip off).
    pub const STOP: (u8, u8) = (0, 13);
    /// Host: the chip's RTC capture sent back (16.3's 26 bytes).
    pub const RTC_ECHO: (u8, u8) = (0, 9);
    /// Chip: once a second, its millisecond clock (arguments 2..6, big-endian).
    pub const CLOCK: (u8, u8) = (16, 0);
    /// Chip: its version, first thing out of the ROM (IFC 'r', radio, ASIC).
    pub const VERSION: (u8, u8) = (16, 2);
    /// Chip: its RTC capture (26 bytes, the first 0) and others.
    pub const CAPTURE: (u8, u8) = (16, 3);
    /// Chip: once a second for each band.
    pub const BAND: (u8, u8) = (17, 6);
    /// Chip: a search started or ended.
    pub const EVENT: (u8, u8) = (18, 0);
    /// Chip: the slots whose searches are done.
    pub const DONE: (u8, u8) = (18, 1);
    /// Chip: an assert in its firmware ([`super::ChipAssert`]).
    pub const ASSERT: (u8, u8) = (19, 0);
}

/// The GPS C/A codes' G2 delays in chips, PRN 1 to 32 (IS-GPS-200, table 3-Ia): how the chip
/// is told which code to search for.
pub const G2_DELAY: [u16; 32] = [
    5, 6, 7, 8, 17, 18, 139, 140, 141, 251, 252, 254, 255, 256, 257, 258, 469, 470, 471, 472, 473, 474, 509, 512, 513,
    514, 515, 516, 859, 860, 861, 862,
];

/// A satellite as the chip numbers them: GPS PRN 1-32 as themselves, GLONASS frequency
/// channels -7..=6 as 0x34..=0x41.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Satellite {
    /// A GPS satellite by its PRN, 1-32.
    Gps(u8),
    /// A GLONASS frequency channel, -7..=6 (the satellites sharing it at the antipodes).
    Glonass(i8),
}

impl Satellite {
    /// The chip's number for it.
    pub const fn id(self) -> u8 {
        match self {
            Self::Gps(prn) => prn,
            Self::Glonass(k) => (0x3B + k as i16) as u8,
        }
    }

    /// From the chip's number.
    pub const fn from_id(id: u8) -> Option<Self> {
        match id {
            1..=32 => Some(Self::Gps(id)),
            0x34..=0x41 => Some(Self::Glonass(id as i8 - 0x3B)),
            _ => None,
        }
    }
}

/// The search strategies `gpsd` uses: GPS first and later passes, GLONASS first and later
/// (indices into the table it sends in the start-up, 4.0, by their look).
pub const STRATEGY_GPS: [u8; 2] = [0x06, 0x07];
/// See [`STRATEGY_GPS`].
pub const STRATEGY_GLONASS: [u8; 2] = [0x1C, 0x1D];

/// RPC 6.0's arguments: search `satellite` in `slot`, by `strategy`. `None` for a GPS PRN out
/// of 1-32 or a GLONASS channel out of -7..=6.
pub fn search(slot: u8, satellite: Satellite, strategy: u8) -> Option<[u8; 10]> {
    let (system, code, band) = match satellite {
        Satellite::Gps(prn) => (0x00, *G2_DELAY.get((prn as usize).checked_sub(1)?)?, 0x00),
        Satellite::Glonass(k) if (-7..=6).contains(&k) => (0x04, k as i16 as u16, 0x01),
        Satellite::Glonass(_) => return None,
    };
    let [high, low] = code.to_be_bytes();
    Some([slot, satellite.id(), system, high, low, strategy, 0x1F, 0x01, band, 0x00])
}

/// RPC 6.5's arguments: `slot` freed.
pub const fn free(slot: u8) -> [u8; 1] {
    [slot]
}

/// A chip's 18.0: a search's start or end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// The slot.
    pub slot: u8,
    /// The chip's number for the satellite ([`Satellite::from_id`]).
    pub satellite: u8,
    /// A time (the chip's, units not known).
    pub time: u16,
    /// 0x5D (GPS) / 0x35 (GLONASS): started; 0x80: ended, nothing found; others not known yet.
    pub state: u8,
    /// The strategy, as asked.
    pub strategy: u8,
}

impl Event {
    /// From an RPC, if it is an 18.0 of the known length.
    pub fn parse(rpc: &Rpc) -> Option<Self> {
        if (rpc.class, rpc.method) != rpc::EVENT {
            return None;
        }
        let &[1, slot, satellite, high, low, state, strategy] = rpc.args else {
            return None;
        };
        Some(Self { slot, satellite, time: u16::from_be_bytes([high, low]), state, strategy })
    }

    /// Whether the search started (else it ended).
    pub const fn started(&self) -> bool {
        matches!(self.state, 0x5D | 0x35)
    }
}

/// A chip's 18.1: the slots whose searches are done.
pub fn done_slots<'a>(rpc: &Rpc<'a>) -> Option<&'a [u8]> {
    if (rpc.class, rpc.method) != rpc::DONE {
        return None;
    }
    let [1, 8, count, slots @ ..] = rpc.args else {
        return None;
    };
    slots.get(..*count as usize)
}

/// A chip's 19.0: an assert failed in its firmware (gpsd's decoder, Ghidra 0x2114xx: a
/// file's code, then four numbers, the first its line by the look).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChipAssert {
    /// The file's code: a letter, `gpsd`'s names for them `ESW_..._FC` ([`ChipAssert::file`]).
    pub code: u8,
    /// The line, by the look.
    pub line: u16,
    /// The other three numbers.
    pub values: [u16; 3],
}

impl ChipAssert {
    /// From an RPC, if it is a 19.0 with a one-letter file code.
    pub fn parse(rpc: &Rpc) -> Option<Self> {
        if (rpc.class, rpc.method) != rpc::ASSERT {
            return None;
        }
        let &[2, code, 0, a, b, c, d, e, f, g, h] = rpc.args else {
            return None;
        };
        let word = |x: u8, y: u8| u16::from_be_bytes([x, y]);
        Some(Self { code, line: word(a, b), values: [word(c, d), word(e, f), word(g, h)] })
    }

    /// The file's name as `gpsd` gives it (its decoder's table, 'A' to 'l'), else "".
    pub fn file(&self) -> &'static str {
        const NAMES: [&str; 44] = [
            "ESW_GCM_FC", "ESW_HRM_FC", "ESW_STM_FC", "ESW_TIM_FC", "ESW_CRPC_FC", "ESW_ACQ_FC", "ESW_CAL_FC",
            "ESW_COP_FC", "ESW_M1_COP_FC", "ESW_TRK_FC", "ESW_BTM_FC", "ESW_JD_FC", "ESW_RM_FC", "ESW_SAT_FC",
            "ESW_SM_FC", "ESW_TM_FC", "ESW_RPC_ENGINE_FC", "ESW_TRANSPORT_FC", "ESW_ISR_FC", "ESW_ISR_T0PATCH_FC",
            "ESW_PATCH_WRAPPER_FC", "ESW_JD_PROCESS_IFC_PATCH_FC", "GEO_CTRL_FC", "GEO_TL_FC", "GEO_SAT_FC",
            "GEO_LOG_FC", "ESW_GEO_FC", "", "GEO_MATRIX_FC", "GEO_RPC_ENGINE_FC", "GEO_MEAS_FC", "LM_PROCESSING_FC",
            "LM_UTILS_FC", "LM_MAIN_FC", "GEO_STATES_FC", "GEO_EVENTS_FC", "GEO_PXY_FC", "ESW_MAIN_FC",
            "CARP_EXCEPTIONS_FC", "ESW_LM_UTILS_FC", "LM_ERRORS_FC", "ESW_TSX_FC", "GEO_MEM_BANK_FC",
            "LM_ONLY_UTILS_FC",
        ];
        self.code.checked_sub(b'A').and_then(|i| NAMES.get(i as usize)).copied().unwrap_or("")
    }
}
