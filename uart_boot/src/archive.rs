//! Archives sent to `POST /tree` ([`crate::net`]): a gzip member opened into memory
//! ([`gunzip`], the inflating done by `miniz_oxide`), and a tar archive walked entry by entry
//! ([`Tar`]). Nothing here touches the card: [`crate::storage::unpack`] writes what [`Tar`]
//! hands out.
//!
//! Of tar: the ustar header, the pax extended header's `path` record and GNU's long name entry
//! (so names longer than 100 bytes arrive whole, whichever the packer writes), files and
//! directories. Every other kind of entry (links, devices) is handed out as [`Kind::Other`],
//! for the caller to count and leave out: the file system here has none of them.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec::Vec;

use miniz_oxide::inflate::TINFLStatus;
use miniz_oxide::inflate::core::{DecompressorOxide, decompress, inflate_flags};

/// Why an archive was not taken.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// The gzip header is cut short, or not deflate's.
    GzipHeader,
    /// The deflate stream is damaged or cut short.
    Inflate,
    /// What it opens to does not fit: the room there is.
    TooLarge(usize),
    /// The opened bytes do not match the member's CRC-32, or its length.
    GzipCheck,
    /// A tar header's checksum is wrong, or an entry runs past the archive's end: its offset.
    TarHeader(usize),
    /// A name that is no path below the root (`..`, empty, not UTF-8, too long): the entry's
    /// offset.
    TarName(usize),
}

const GZIP_MAGIC: [u8; 2] = [0x1f, 0x8b];
const GZIP_DEFLATE: u8 = 8;
const FLAG_HEADER_CRC: u8 = 1 << 1;
const FLAG_EXTRA: u8 = 1 << 2;
const FLAG_NAME: u8 = 1 << 3;
const FLAG_COMMENT: u8 = 1 << 4;
/// The CRC-32 and the length that end a member.
const GZIP_TRAILER: usize = 8;

/// Whether `data` starts as a gzip member does.
pub fn is_gzip(data: &[u8]) -> bool {
    data.starts_with(&GZIP_MAGIC)
}

/// Opens the gzip member at the start of `packed` into `out`: how many bytes it opened to,
/// checked against the member's CRC-32 and length. What follows the member is ignored.
pub fn gunzip(packed: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    let header = packed.get(..10).ok_or(Error::GzipHeader)?;
    if header[..2] != GZIP_MAGIC || header[2] != GZIP_DEFLATE {
        return Err(Error::GzipHeader);
    }
    let flags = header[3];
    let mut at = 10;
    if flags & FLAG_EXTRA != 0 {
        let length = packed.get(at..at + 2).ok_or(Error::GzipHeader)?;
        at += 2 + usize::from(u16::from_le_bytes([length[0], length[1]]));
    }
    for flag in [FLAG_NAME, FLAG_COMMENT] {
        if flags & flag != 0 {
            let text = packed.get(at..).ok_or(Error::GzipHeader)?;
            at += text.iter().position(|&byte| byte == 0).ok_or(Error::GzipHeader)? + 1;
        }
    }
    if flags & FLAG_HEADER_CRC != 0 {
        at += 2;
    }
    let stream = packed.get(at..).ok_or(Error::GzipHeader)?;

    // About 11 KiB of state: on the heap, not this loader's stack.
    let mut state = Box::new(DecompressorOxide::new());
    // All of the input is here, and the output is one buffer, not a window that wraps.
    let flags = inflate_flags::TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF;
    let (status, consumed, written) = decompress(&mut state, stream, out, 0, flags);
    match status {
        TINFLStatus::Done => {}
        TINFLStatus::HasMoreOutput => return Err(Error::TooLarge(out.len())),
        _ => return Err(Error::Inflate),
    }
    let trailer = stream.get(consumed..consumed + GZIP_TRAILER).ok_or(Error::GzipCheck)?;
    let word = |at: usize| u32::from_le_bytes([trailer[at], trailer[at + 1], trailer[at + 2], trailer[at + 3]]);
    if word(0) != crate::crc::crc32(&out[..written]) || word(4) != written as u32 {
        return Err(Error::GzipCheck);
    }
    Ok(written)
}

const BLOCK: usize = 512;
/// Where a header's fields are.
const NAME: core::ops::Range<usize> = 0..100;
const SIZE: core::ops::Range<usize> = 124..136;
const CHECKSUM: core::ops::Range<usize> = 148..156;
const TYPE: usize = 156;
const MAGIC: core::ops::Range<usize> = 257..262;
const PREFIX: core::ops::Range<usize> = 345..500;
/// The longest path handed out.
pub const PATH_MAX: usize = 255;

/// What an entry is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    File,
    Directory,
    /// Something this file system has not: a link, a device. Its type byte.
    Other(u8),
}

/// One entry of an archive.
#[derive(Debug)]
pub struct Entry<'a> {
    /// From the root, `/`-separated, with no `/` first or last and no `.` or `..` in it. Empty
    /// for the archive's own root (`./`).
    pub path: String,
    pub kind: Kind,
    /// A file's bytes.
    pub data: &'a [u8],
}

/// The entries of a tar archive, in its order.
pub struct Tar<'a> {
    bytes: &'a [u8],
    at: usize,
    /// The name the next entry takes, from a pax header or a long name entry before it.
    long_name: Option<Vec<u8>>,
}

impl<'a> Tar<'a> {
    pub fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, at: 0, long_name: None }
    }
}

/// A header field holding text: up to its first NUL.
fn text(field: &[u8]) -> &[u8] {
    &field[..field.iter().position(|&byte| byte == 0).unwrap_or(field.len())]
}

/// A header field holding an octal number, padded with spaces and NULs.
fn octal(field: &[u8]) -> Option<usize> {
    let digits = text(field).trim_ascii();
    if digits.is_empty() {
        return Some(0);
    }
    digits.iter().try_fold(0usize, |value, &byte| {
        matches!(byte, b'0'..=b'7').then(|| value.checked_mul(8)?.checked_add(usize::from(byte - b'0')))?
    })
}

/// The `path` record of a pax extended header: records of `<length> <key>=<value>\n`, the
/// length counting all of the record.
fn pax_path(mut records: &[u8]) -> Option<Vec<u8>> {
    let mut path = None;
    while !records.is_empty() {
        let space = records.iter().position(|&byte| byte == b' ')?;
        let length = core::str::from_utf8(&records[..space]).ok()?.parse::<usize>().ok()?;
        let record = records.get(space + 1..length)?;
        if let Some(value) = record.strip_prefix(b"path=") {
            path = Some(value.strip_suffix(b"\n").unwrap_or(value).to_vec());
        }
        records = &records[length..];
    }
    path
}

/// `name` as a path below the root: `./` and `/` in front and `/` behind dropped, and nothing
/// that would leave the root or name nothing.
fn clean(name: &[u8]) -> Option<String> {
    let name = core::str::from_utf8(name).ok()?;
    let mut path = String::new();
    for part in name.split('/') {
        match part {
            "" | "." => continue,
            ".." => return None,
            part if part.contains('\0') => return None,
            part => {
                if !path.is_empty() {
                    path.push('/');
                }
                path.push_str(part);
            }
        }
    }
    (path.len() <= PATH_MAX).then_some(path)
}

impl<'a> Iterator for Tar<'a> {
    type Item = Result<Entry<'a>, Error>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let offset = self.at;
            // The end: two blocks of zeros, or (from some packers) just the bytes' end.
            let header = self.bytes.get(offset..offset + BLOCK)?;
            if header.iter().all(|&byte| byte == 0) {
                return None;
            }
            // The checksum: the header's bytes summed with its own field as spaces.
            let sum: usize = header
                .iter()
                .enumerate()
                .map(|(at, &byte)| if CHECKSUM.contains(&at) { 32 } else { usize::from(byte) })
                .sum();
            let fields = octal(&header[CHECKSUM]).zip(octal(&header[SIZE]));
            let Some((_, size)) = fields.filter(|&(checksum, _)| checksum == sum) else {
                return Some(Err(Error::TarHeader(offset)));
            };
            let data_at = offset + BLOCK;
            let Some(data) = data_at.checked_add(size).and_then(|end| self.bytes.get(data_at..end)) else {
                return Some(Err(Error::TarHeader(offset)));
            };
            self.at = data_at + size.next_multiple_of(BLOCK);

            let kind = match header[TYPE] {
                // The next entry's name, whole.
                b'x' => {
                    if let Some(path) = pax_path(data) {
                        self.long_name = Some(path);
                    }
                    continue;
                }
                b'L' => {
                    self.long_name = Some(text(data).to_vec());
                    continue;
                }
                // Settings for every entry after it: none that matter here.
                b'g' => continue,
                b'0' | 0 | b'7' => Kind::File,
                b'5' => Kind::Directory,
                other => Kind::Other(other),
            };
            let name = match self.long_name.take() {
                Some(name) => name,
                None => {
                    let mut name = Vec::new();
                    // ustar splits a long name: `prefix/name`.
                    if &header[MAGIC] == b"ustar" && !text(&header[PREFIX]).is_empty() {
                        name.extend_from_slice(text(&header[PREFIX]));
                        name.push(b'/');
                    }
                    name.extend_from_slice(text(&header[NAME]));
                    name
                }
            };
            // An old archive's directory is a file whose name ends in `/`.
            let kind = if kind == Kind::File && name.ends_with(b"/") { Kind::Directory } else { kind };
            return Some(match clean(&name) {
                Some(path) => Ok(Entry { path, kind, data: if kind == Kind::File { data } else { &[] } }),
                None => Err(Error::TarName(offset)),
            });
        }
    }
}
