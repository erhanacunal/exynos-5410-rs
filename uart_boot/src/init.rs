//! The program booted at power-on: `init`, looked for on USERDATA the way Linux looks for its
//! first program (`init/main.c`, `kernel_init`), and what a script among them is handed.
//!
//! # Where
//!
//! The path an `init=` on SBOOT's command line names, if there is one, then [`PATHS`] in order.
//! The first that can be started is: one that is missing, or is nothing this loader can start,
//! is passed over (and said, but for a missing one of [`PATHS`]), as Linux goes on to the next
//! when one does not execute.
//!
//! # What
//!
//! - An **image**: a `make bin` output, `<app>.bin`, as it is sent to `POST /boot` (the zImage
//!   magic of `startup.s` at 0x24). It is read into the stage and started.
//! - A **script**: a file that starts with `#!`. Its first line names its interpreter, an image
//!   on USERDATA by its path from the root, and at most one argument, all that follows the
//!   path (`#!/boot/kernel.bin console=uart2 quiet`). The interpreter is read into the stage
//!   and started in the script's place; one level: an interpreter is an image. A script is at
//!   most [`SCRIPT_MAX`] bytes.
//!
//! # What the interpreter is handed
//!
//! Linux starts an interpreter with the first line's argument and the script's path as its
//! arguments. An image's arguments are its ATAGS, so the list SBOOT left is written again in
//! its place ([`parameters`]), the same but for:
//!
//! - `ATAG_CMDLINE`: SBOOT's command line, then the first line's argument as it is written, if
//!   there is one, then `script=<path>`, the script's path on USERDATA.
//! - `ATAG_INITRD2`: where the script's bytes are in DRAM, all of them, the first line too,
//!   and how many. They lie right after the list, below the image's link address, where
//!   nothing an image does at startup reaches. (An `ATAG_INITRD2` of SBOOT's is left out.)
//!
//! An image started as itself gets SBOOT's list untouched.
//!
//! Nothing here knows the card or the registers: [`find`] works on a mounted file system and
//! [`parameters`] on words.

use alloc::string::String;
use alloc::vec::Vec;

use exynos_5410_ext4::ext4_rs::{self, BlockDevice, Ext4, Kind};

use crate::tree::clean_path;
use crate::{ZIMAGE_MAGIC, ZIMAGE_MAGIC_OFFSET};

/// Where `init` is looked for, in this order: Linux's own list.
pub const PATHS: [&str; 4] = ["/sbin/init", "/etc/init", "/bin/init", "/bin/sh"];
/// The command line's parameter that names a path to try first.
const PARAMETER: &str = "init=";
/// The command line's parameter the interpreter finds the script's path in.
const SCRIPT_PARAMETER: &str = "script=";
/// A script's first line is read this far (Linux reads 256 bytes of the file).
const SCRIPT_LINE_MAX: usize = 256;
/// The longest script: it must fit, with the ATAGS, below the image's link address.
pub const SCRIPT_MAX: usize = 16 * 1024;

const ATAG_NONE: u32 = 0x0000_0000;
const ATAG_CMDLINE: u32 = 0x5441_0009;
const ATAG_INITRD2: u32 = 0x5442_0005;

/// The script an interpreter is started for.
pub struct Script {
    /// Its path on USERDATA.
    pub path: String,
    /// What follows the interpreter's path on its first line.
    pub argument: Option<String>,
    /// All of it.
    pub text: Vec<u8>,
}

/// What [`find`] found, its image in the stage.
pub struct Init {
    /// The image's path: `init` itself, or the interpreter of the script it is.
    pub path: String,
    /// The image's length.
    pub len: usize,
    /// The script, when `init` is one.
    pub script: Option<Script>,
}

/// Why a path was passed over. Printed with `{:?}`, so the fields are read only there.
#[derive(Debug)]
#[allow(dead_code)]
pub enum Why {
    /// Nothing is there.
    Missing,
    /// No path from the root.
    BadPath,
    /// A directory, or something else that is no file.
    NotFile,
    /// Longer than the stage: its length.
    TooLarge(u64),
    /// Neither an image (no zImage magic) nor a script.
    NotImage,
    /// A script longer than [`SCRIPT_MAX`]: its length.
    ScriptTooLong(usize),
    /// A script whose first line names no path.
    NoInterpreter,
    /// A script whose interpreter, at this path, is missing or is no image.
    Interpreter(String),
    Fs(ext4_rs::Error),
}

impl From<ext4_rs::Error> for Why {
    fn from(error: ext4_rs::Error) -> Self {
        match error {
            ext4_rs::Error::NotFound => Self::Missing,
            other => Self::Fs(other),
        }
    }
}

/// The path the last `init=` of `cmdline` names.
pub fn requested(cmdline: &str) -> Option<&str> {
    cmdline
        .split_ascii_whitespace()
        .filter_map(|word| word.strip_prefix(PARAMETER))
        .next_back()
        .filter(|path| !path.is_empty())
}

/// A script's first line: the interpreter's path and the one argument that may follow it
/// (`#!/boot/kernel.bin console=uart2 quiet`). `None` if `bytes` is not a script.
pub fn interpreter(bytes: &[u8]) -> Option<(&[u8], Option<&[u8]>)> {
    let line = bytes.strip_prefix(b"#!")?;
    let line = &line[..line.len().min(SCRIPT_LINE_MAX)];
    let line = line.split(|&byte| byte == b'\n' || byte == b'\r').next()?.trim_ascii();
    let end = line.iter().position(u8::is_ascii_whitespace).unwrap_or(line.len());
    let argument = line[end..].trim_ascii();
    Some((&line[..end], (!argument.is_empty()).then_some(argument)))
}

/// Whether `bytes` is an image of ours: the zImage magic of `startup.s`.
pub fn is_image(bytes: &[u8]) -> bool {
    bytes
        .get(ZIMAGE_MAGIC_OFFSET..ZIMAGE_MAGIC_OFFSET + 4)
        .is_some_and(|magic| magic == ZIMAGE_MAGIC.to_le_bytes())
}

/// The file at `path` (clean) read into the start of `stage`: its length.
async fn read<D: BlockDevice>(fs: &mut Ext4<D>, path: &str, stage: &mut [u8]) -> Result<usize, Why> {
    let ino = fs.lookup(path).await?.ok_or(Why::Missing)?;
    let metadata = fs.metadata(ino).await?;
    if metadata.kind != Kind::File {
        return Err(Why::NotFile);
    }
    if metadata.size > stage.len() as u64 {
        return Err(Why::TooLarge(metadata.size));
    }
    let size = metadata.size as usize;
    let mut done = 0;
    while done < size {
        let read = fs.read_at(ino, done as u64, &mut stage[done..size]).await?;
        if read == 0 {
            break;
        }
        done += read;
    }
    Ok(done)
}

/// What is at `path`, if it can be started: its image in the stage.
async fn load<D: BlockDevice>(fs: &mut Ext4<D>, path: &str, stage: &mut [u8]) -> Result<Init, Why> {
    let path = clean_path(path).filter(|path| path != "/").ok_or(Why::BadPath)?;
    let len = read(fs, &path, stage).await?;
    let file = &stage[..len];
    let Some((program, argument)) = interpreter(file) else {
        return if is_image(file) { Ok(Init { path, len, script: None }) } else { Err(Why::NotImage) };
    };
    if len > SCRIPT_MAX {
        return Err(Why::ScriptTooLong(len));
    }
    let text = |bytes: &[u8]| core::str::from_utf8(bytes).ok().map(String::from).ok_or(Why::NoInterpreter);
    let program = clean_path(&text(program)?).filter(|path| path != "/").ok_or(Why::NoInterpreter)?;
    let script = Script { path, argument: argument.map(text).transpose()?, text: file.to_vec() };
    match read(fs, &program, stage).await {
        Ok(len) if is_image(&stage[..len]) => Ok(Init { path: program, len, script: Some(script) }),
        // One level: a script is no interpreter.
        Ok(_) | Err(Why::Missing | Why::NotFile | Why::TooLarge(_)) => Err(Why::Interpreter(program)),
        Err(why) => Err(why),
    }
}

/// Looks for `init`: at `requested` first (the command line's `init=`), then at [`PATHS`]. The
/// first that can be started is read into the start of `stage`; `passed` hears of each path
/// passed over and why, but for the ones of [`PATHS`] that are just not there.
pub async fn find<D: BlockDevice>(
    fs: &mut Ext4<D>,
    requested: Option<&str>,
    stage: &mut [u8],
    mut passed: impl FnMut(&str, &Why),
) -> Option<Init> {
    let defaults = PATHS.into_iter().filter(|&path| Some(path) != requested);
    for (index, path) in requested.into_iter().chain(defaults).enumerate() {
        let asked_for = requested.is_some() && index == 0;
        match load(fs, path, stage).await {
            Ok(init) => return Some(init),
            Err(Why::Missing) if !asked_for => {}
            Err(why) => passed(path, &why),
        }
    }
    None
}

/// One `ATAG_CMDLINE` holding `old`, then `extra` after a space.
fn push_cmdline(list: &mut Vec<u32>, old: &[u8], extra: &str) {
    let mut text = Vec::with_capacity(old.len() + extra.len() + 5);
    text.extend_from_slice(old.trim_ascii_end());
    if !text.is_empty() {
        text.push(b' ');
    }
    text.extend_from_slice(extra.as_bytes());
    // The text ends with a zero, and the tag at a word.
    text.push(0);
    text.resize(text.len().next_multiple_of(4), 0);
    list.push(2 + (text.len() / 4) as u32);
    list.push(ATAG_CMDLINE);
    list.extend(text.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word)));
}

/// What goes to `base`, where the ATAGS list `tags` (its words, with or without its end) was
/// read from, for the interpreter of `script`: the list again with the command line made
/// longer and the script as its `ATAG_INITRD2` (see [the module](self)), then the script.
pub fn parameters(tags: &[u32], base: u32, script: &Script) -> Vec<u8> {
    let mut extra = String::new();
    if let Some(argument) = &script.argument {
        extra.push_str(argument);
        extra.push(' ');
    }
    extra.push_str(SCRIPT_PARAMETER);
    extra.push_str(&script.path);

    let mut list: Vec<u32> = Vec::with_capacity(tags.len() + extra.len() / 4 + 16);
    let mut has_cmdline = false;
    let mut at = 0;
    while let Some(&[words, number]) = tags.get(at..at + 2) {
        let words = words as usize;
        if number == ATAG_NONE || words < 2 || at + words > tags.len() {
            break;
        }
        let tag = &tags[at..at + words];
        at += words;
        match number {
            ATAG_INITRD2 => {}
            // A second command line would be the one read: one is written.
            ATAG_CMDLINE if has_cmdline => {}
            ATAG_CMDLINE => {
                has_cmdline = true;
                let bytes: Vec<u8> = tag[2..].iter().flat_map(|word| word.to_le_bytes()).collect();
                let end = bytes.iter().position(|&byte| byte == 0).unwrap_or(bytes.len());
                push_cmdline(&mut list, &bytes[..end], &extra);
            }
            _ => list.extend_from_slice(tag),
        }
    }
    if !has_cmdline {
        push_cmdline(&mut list, b"", &extra);
    }
    // The script lies after this tag and the list's end, two words.
    let start = base + (list.len() as u32 + 4 + 2) * 4;
    list.extend_from_slice(&[4, ATAG_INITRD2, start, script.text.len() as u32, 0, ATAG_NONE]);
    let mut bytes: Vec<u8> = list.iter().flat_map(|word| word.to_le_bytes()).collect();
    bytes.extend_from_slice(&script.text);
    bytes
}
