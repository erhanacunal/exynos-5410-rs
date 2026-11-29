//! The ATAGS list the bootloader passes in `r2`: the DRAM ranges Linux may use, the command
//! line, the board revision and serial number.
//!
//! Tag numbers: the vendor kernel's `arch/arm/include/asm/setup.h`. Each tag is a header of
//! two words, its size in words (header included) and its number, then its data; the list ends
//! with `ATAG_NONE`. The board file `mach-universal5410.c` has no memory banks of its own, so
//! these are all Linux learns about DRAM.

use core::ptr;

use crate::soc;

const ATAG_NONE: u32 = 0x0000_0000;
const ATAG_CORE: u32 = 0x5441_0001;
const ATAG_MEM: u32 = 0x5441_0002;
const ATAG_SERIAL: u32 = 0x5441_0006;
const ATAG_REVISION: u32 = 0x5441_0007;
const ATAG_CMDLINE: u32 = 0x5441_0009;
const ATAG_INITRD2: u32 = 0x5442_0005;

/// Gives up after this many tags: a list that long is not an ATAGS list.
const MAX_TAGS: usize = 256;
/// The command line is cut at this many bytes.
const MAX_CMDLINE: usize = 4096;

/// One tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tag {
    /// `ATAG_CORE`, the first tag.
    Core,
    /// `ATAG_MEM`: `size` bytes of DRAM from `start`.
    Mem {
        /// First byte.
        start: u32,
        /// Length in bytes.
        size: u32,
    },
    /// `ATAG_CMDLINE`: the kernel command line.
    Cmdline(&'static str),
    /// `ATAG_INITRD2`: the ramdisk, physical address and size.
    Initrd {
        /// First byte.
        start: u32,
        /// Length in bytes.
        size: u32,
    },
    /// `ATAG_SERIAL`: the board's serial number, low and high words.
    Serial(u32, u32),
    /// `ATAG_REVISION`: the board revision.
    Revision(u32),
    /// Any other tag: its number and its data, in words.
    Other(u32, usize),
}

/// Iterator over the ATAGS list at an address.
#[derive(Clone, Debug)]
pub struct Atags {
    next: usize,
    seen: usize,
}

fn word(address: usize) -> u32 {
    // SAFETY: `Atags::new` checked that the list starts in DRAM, and `next` keeps every read
    // inside it; DRAM is always readable, and the bootloader's list is not written meanwhile.
    unsafe { ptr::read_volatile(address as *const u32) }
}

fn in_dram(address: usize, len: usize) -> bool {
    address >= soc::DRAM_BASE
        && address
            .checked_add(len)
            .is_some_and(|end| end <= soc::DRAM_BASE + soc::DRAM_SIZE)
}

impl Atags {
    /// The list at `address`, the bootloader's `r2`, if it starts with `ATAG_CORE`.
    pub fn new(address: u32) -> Option<Self> {
        let address = address as usize;
        if !address.is_multiple_of(4) || !in_dram(address, 8) || word(address + 4) != ATAG_CORE {
            return None;
        }
        Some(Self {
            next: address,
            seen: 0,
        })
    }

    /// The command line, if the list has one.
    pub fn cmdline(&self) -> Option<&'static str> {
        self.clone().find_map(|tag| match tag {
            Tag::Cmdline(text) => Some(text),
            _ => None,
        })
    }
}

impl Iterator for Atags {
    type Item = Tag;

    fn next(&mut self) -> Option<Tag> {
        if self.seen >= MAX_TAGS || !in_dram(self.next, 8) {
            return None;
        }
        let words = word(self.next) as usize;
        let number = word(self.next + 4);
        if number == ATAG_NONE || words < 2 || !in_dram(self.next, words * 4) {
            return None;
        }
        let data = self.next + 8;
        let data_words = words - 2;
        self.next += words * 4;
        self.seen += 1;
        Some(match number {
            ATAG_CORE => Tag::Core,
            ATAG_MEM if data_words >= 2 => Tag::Mem {
                size: word(data),
                start: word(data + 4),
            },
            ATAG_INITRD2 if data_words >= 2 => Tag::Initrd {
                start: word(data),
                size: word(data + 4),
            },
            ATAG_SERIAL if data_words >= 2 => Tag::Serial(word(data), word(data + 4)),
            ATAG_REVISION if data_words >= 1 => Tag::Revision(word(data)),
            ATAG_CMDLINE => {
                let max = (data_words * 4).min(MAX_CMDLINE);
                let mut len = 0;
                // SAFETY: inside the tag, which `in_dram` checked above.
                while len < max && unsafe { ptr::read_volatile((data + len) as *const u8) } != 0 {
                    len += 1;
                }
                // SAFETY: `len` bytes of the tag, in DRAM that nothing writes while the
                // program runs (it lies below the image, `Makefile.boot` `params_phys-y`).
                let bytes = unsafe { core::slice::from_raw_parts(data as *const u8, len) };
                Tag::Cmdline(core::str::from_utf8(bytes).unwrap_or("<not UTF-8>"))
            }
            other => Tag::Other(other, data_words),
        })
    }
}
