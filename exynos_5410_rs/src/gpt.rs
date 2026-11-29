//! The GUID partition table (UEFI specification, chapter 5): its header at block 1 and its
//! entries, read through any block reader. Read only.
//!
//! Both checksums are checked: the header's over its own bytes (the checksum field taken as
//! zero), and the entries' over the whole entry array.

use crate::crc32;

/// Bytes in one block, as the table is laid out on the eMMC.
pub const BLOCK_SIZE: usize = 512;
/// `"EFI PART"`.
pub const SIGNATURE: [u8; 8] = *b"EFI PART";
/// Characters of a partition name kept (the entry holds 36 UTF-16 code units).
pub const NAME_LEN: usize = 36;

/// Why the table was not read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// Reading a block failed.
    Read(E),
    /// Block 1 does not start with [`SIGNATURE`]: no GPT (an MBR only, perhaps).
    NoSignature,
    /// The header's checksum does not match: stored, computed.
    HeaderCrc(u32, u32),
    /// The entries' checksum does not match: stored, computed.
    EntriesCrc(u32, u32),
    /// An entry size or count this reader does not take.
    Layout(u32, u32),
}

/// The table's header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// `Revision`.
    pub revision: u32,
    /// The first and last blocks partitions may use.
    pub first_usable: u64,
    #[allow(missing_docs)]
    pub last_usable: u64,
    /// Where the backup header is.
    pub alternate: u64,
    /// The disk's GUID, as stored (mixed endian).
    pub disk_guid: [u8; 16],
    /// The first block of the entry array.
    pub entries_lba: u64,
    /// Entries in the array, and the size of each.
    pub entry_count: u32,
    #[allow(missing_docs)]
    pub entry_size: u32,
    /// The entry array's checksum, as stored.
    pub entries_crc: u32,
}

/// One partition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Its type GUID, as stored.
    pub type_guid: [u8; 16],
    /// Its first and last blocks, inclusive.
    pub first: u64,
    #[allow(missing_docs)]
    pub last: u64,
    /// Attribute flags.
    pub attributes: u64,
    /// Its name, ASCII (other characters as `?`), zero-padded.
    pub name: [u8; NAME_LEN],
}

impl Entry {
    /// Its name, without the padding.
    pub fn name(&self) -> &str {
        let len = self.name.iter().position(|&c| c == 0).unwrap_or(NAME_LEN);
        core::str::from_utf8(&self.name[..len]).unwrap_or("?")
    }

    /// Its length in blocks.
    pub fn blocks(&self) -> u64 {
        self.last + 1 - self.first
    }
}

fn u32_at(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

fn u64_at(bytes: &[u8], at: usize) -> u64 {
    u64::from(u32_at(bytes, at)) | u64::from(u32_at(bytes, at + 4)) << 32
}

/// Checks and decodes a header block.
pub fn parse_header<E>(block: &[u8; BLOCK_SIZE]) -> Result<Header, Error<E>> {
    if block[..8] != SIGNATURE {
        return Err(Error::NoSignature);
    }
    let size = (u32_at(block, 12) as usize).clamp(92, BLOCK_SIZE);
    let stored = u32_at(block, 16);
    let mut copy = *block;
    copy[16..20].fill(0);
    let computed = crc32::crc32(&copy[..size]);
    if stored != computed {
        return Err(Error::HeaderCrc(stored, computed));
    }
    let mut disk_guid = [0; 16];
    disk_guid.copy_from_slice(&block[56..72]);
    Ok(Header {
        revision: u32_at(block, 8),
        alternate: u64_at(block, 32),
        first_usable: u64_at(block, 40),
        last_usable: u64_at(block, 48),
        disk_guid,
        entries_lba: u64_at(block, 72),
        entry_count: u32_at(block, 80),
        entry_size: u32_at(block, 84),
        entries_crc: u32_at(block, 88),
    })
}

/// Decodes one entry, `None` for an unused one (type GUID all zero).
pub fn parse_entry(bytes: &[u8]) -> Option<Entry> {
    let mut type_guid = [0; 16];
    type_guid.copy_from_slice(&bytes[..16]);
    if type_guid == [0; 16] {
        return None;
    }
    let mut name = [0; NAME_LEN];
    for (i, c) in name.iter_mut().enumerate() {
        let unit = u16::from_le_bytes([bytes[56 + 2 * i], bytes[57 + 2 * i]]);
        *c = match unit {
            0 => break,
            0x20..=0x7E => unit as u8,
            _ => b'?',
        };
    }
    Some(Entry {
        type_guid,
        first: u64_at(bytes, 32),
        last: u64_at(bytes, 40),
        attributes: u64_at(bytes, 48),
        name,
    })
}

/// Reads the header at block 1 and the entries, with `read(block, buffer)` reading one block.
/// Fills `entries` with the used ones in table order and returns the header and how many were
/// found (more than `entries.len()` if it is too short; the rest are checked but not kept).
pub fn read<E>(
    mut read: impl FnMut(u32, &mut [u8; BLOCK_SIZE]) -> Result<(), E>,
    entries: &mut [Entry],
) -> Result<(Header, usize), Error<E>> {
    let mut block = [0u8; BLOCK_SIZE];
    read(1, &mut block).map_err(Error::Read)?;
    let header = parse_header(&block)?;
    let size = header.entry_size;
    if !(128..=BLOCK_SIZE as u32).contains(&size)
        || !(BLOCK_SIZE as u32).is_multiple_of(size)
        || header.entry_count > 1024
    {
        return Err(Error::Layout(header.entry_size, header.entry_count));
    }
    let per_block = BLOCK_SIZE as u32 / size;
    let blocks = header.entry_count.div_ceil(per_block);
    let mut crc = crc32::START;
    let mut found = 0;
    let mut left = header.entry_count;
    for b in 0..blocks {
        read(header.entries_lba as u32 + b, &mut block).map_err(Error::Read)?;
        let in_block = left.min(per_block);
        crc = crc32::update(crc, &block[..(in_block * size) as usize]);
        for i in 0..in_block as usize {
            if let Some(entry) = parse_entry(&block[i * size as usize..(i + 1) * size as usize]) {
                if let Some(slot) = entries.get_mut(found) {
                    *slot = entry;
                }
                found += 1;
            }
        }
        left -= in_block;
    }
    let computed = crc32::finish(crc);
    if header.entries_crc != computed {
        return Err(Error::EntriesCrc(header.entries_crc, computed));
    }
    Ok((header, found))
}
