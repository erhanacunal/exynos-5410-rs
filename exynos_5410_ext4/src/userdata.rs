//! Whether USERDATA is ours, or must be formatted first: the rule the user agreed to.
//!
//! Every start reads the ext4 superblock at byte 1024 of the partition. The magic 0xEF53 with
//! the volume label [`LABEL`] means ours: mounted, never formatted. Anything else (Android's
//! ext4, whose label is empty or `data`; encrypted data; zeros) is [`Verdict::Foreign`]: it may
//! be formatted, which erases it, but only when the GPT entry is exactly the USERDATA this phone
//! has ([`NAME`], [`FIRST`], [`BLOCKS`], the last partition of the table), and only after the
//! user has pressed a key on the phone; the caller asks. Any other layout is
//! [`Verdict::Refused`], and nothing is written.

use exynos_5410_rs::drivers::mmc::{self, Mmc};
use exynos_5410_rs::gpt::Entry;

/// The volume label that marks the file system as ours.
pub const LABEL: &[u8] = b"exynos5410";
/// The partition, as this phone's GPT has it (measured, `emmc_test`).
pub const NAME: &str = "USERDATA";
/// Its first block and its size, in 512-byte blocks.
pub const FIRST: u64 = 12_009_472;
#[allow(missing_docs)]
pub const BLOCKS: u64 = 18_759_680;

/// The superblock's offset in the partition, and the fields read from it (`ext4.h`).
const SUPERBLOCK_BYTE: usize = 1024;
const MAGIC_AT: usize = 0x38;
const MAGIC: u16 = 0xEF53;
const BLOCKS_COUNT_AT: usize = 0x04;
const LOG_BLOCK_SIZE_AT: usize = 0x18;
const COMPAT_AT: usize = 0x5C;
const INCOMPAT_AT: usize = 0x60;
const RO_COMPAT_AT: usize = 0x64;
const LABEL_AT: usize = 0x78;
const LABEL_LEN: usize = 16;
const LAST_MOUNTED_AT: usize = 0x88;
const LAST_MOUNTED_LEN: usize = 64;

/// What the superblock's place holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Superblock {
    /// The magic, 0xEF53 for ext2, 3 and 4.
    pub magic: u16,
    /// Blocks (low 32 bits) and their size in bytes.
    pub blocks: u32,
    #[allow(missing_docs)]
    pub block_size: u64,
    /// The feature sets.
    pub compat: u32,
    #[allow(missing_docs)]
    pub incompat: u32,
    #[allow(missing_docs)]
    pub ro_compat: u32,
    /// The volume label and the last mount point, NUL padded.
    pub label: [u8; LABEL_LEN],
    #[allow(missing_docs)]
    pub last_mounted: [u8; LAST_MOUNTED_LEN],
    /// Whether all 1024 bytes are zero, or all 0xFF (erased).
    pub blank: bool,
}

impl Superblock {
    fn parse(raw: &[u8; 1024]) -> Self {
        let u32_at = |at: usize| u32::from_le_bytes([raw[at], raw[at + 1], raw[at + 2], raw[at + 3]]);
        let mut label = [0; LABEL_LEN];
        label.copy_from_slice(&raw[LABEL_AT..LABEL_AT + LABEL_LEN]);
        let mut last_mounted = [0; LAST_MOUNTED_LEN];
        last_mounted.copy_from_slice(&raw[LAST_MOUNTED_AT..LAST_MOUNTED_AT + LAST_MOUNTED_LEN]);
        Self {
            magic: u16::from_le_bytes([raw[MAGIC_AT], raw[MAGIC_AT + 1]]),
            blocks: u32_at(BLOCKS_COUNT_AT),
            block_size: 1024u64 << u32_at(LOG_BLOCK_SIZE_AT).min(16),
            compat: u32_at(COMPAT_AT),
            incompat: u32_at(INCOMPAT_AT),
            ro_compat: u32_at(RO_COMPAT_AT),
            label,
            last_mounted,
            blank: raw.iter().all(|&b| b == 0) || raw.iter().all(|&b| b == 0xFF),
        }
    }

    /// Whether it is an ext2, 3 or 4 superblock.
    pub const fn is_ext(&self) -> bool {
        self.magic == MAGIC
    }

    /// The label, without the padding (lossy: not UTF-8 shows as `?`).
    pub fn label(&self) -> &str {
        text(&self.label)
    }

    /// The last mount point, without the padding.
    pub fn last_mounted(&self) -> &str {
        text(&self.last_mounted)
    }

    /// Whether it carries our label.
    pub fn is_ours(&self) -> bool {
        self.is_ext() && self.label[..LABEL.len()] == *LABEL && self.label[LABEL.len()..].iter().all(|&b| b == 0)
    }
}

fn text(bytes: &[u8]) -> &str {
    let len = bytes.iter().position(|&c| c == 0).unwrap_or(bytes.len());
    core::str::from_utf8(&bytes[..len]).unwrap_or("?")
}

/// Why the partition may not be formatted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The table has no partition named [`NAME`].
    Missing,
    /// It is there, but not where this phone has it. Holds its first block and size.
    Moved(u64, u64),
    /// It is not the last partition of the table.
    NotLast,
}

/// The rule's answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Ours: mount it.
    Ours,
    /// Not ours: may be formatted, after the user's key.
    Foreign,
    /// Must not be written.
    Refused(Refusal),
}

/// The partition, its superblock, and the verdict.
#[derive(Clone, Copy, Debug)]
pub struct Inspection {
    /// The GPT entry, when there is one.
    pub entry: Option<Entry>,
    /// What its superblock's place holds, when it could be read.
    pub superblock: Option<Superblock>,
    /// The rule's answer.
    pub verdict: Verdict,
}

/// Applies the rule to the table's `entries` (all of them, in table order), reading the
/// superblock with `card`. Writes nothing.
pub fn inspect(card: &Mmc, entries: &[Entry]) -> Result<Inspection, mmc::Error> {
    let Some(index) = entries.iter().position(|e| e.name() == NAME) else {
        return Ok(Inspection { entry: None, superblock: None, verdict: Verdict::Refused(Refusal::Missing) });
    };
    let entry = entries[index];
    let mut raw = [0u8; SUPERBLOCK_BYTE];
    let sector = entry.first + (SUPERBLOCK_BYTE / mmc::BLOCK_SIZE) as u64;
    card.read_blocks(sector as u32, &mut raw)?;
    let superblock = Superblock::parse(&raw);
    let verdict = if entry.first != FIRST || entry.blocks() != BLOCKS {
        Verdict::Refused(Refusal::Moved(entry.first, entry.blocks()))
    } else if index != entries.len() - 1 || entries.iter().any(|e| e.first > entry.first) {
        Verdict::Refused(Refusal::NotLast)
    } else if superblock.is_ours() {
        Verdict::Ours
    } else {
        Verdict::Foreign
    };
    Ok(Inspection { entry: Some(entry), superblock: Some(superblock), verdict })
}

/// Format options for USERDATA: our label, `uuid` (random, so two file systems never share
/// one), `ext4_rs`'s defaults otherwise.
pub fn format_options(uuid: [u8; 16]) -> ext4_rs::FormatOptions {
    let mut label = [0; LABEL_LEN];
    label[..LABEL.len()].copy_from_slice(LABEL);
    ext4_rs::FormatOptions { uuid, label, ..Default::default() }
}
