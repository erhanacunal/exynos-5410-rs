//! The files of the system an application starts from USERDATA, written through a mounted
//! file system: a tar archive unpacked ([`unpack`]), single files and directories written,
//! removed and listed by path. [`crate::storage`] mounts USERDATA around each of these;
//! nothing here knows the card, so all of it is tried on a host against a disk in memory.
//!
//! Paths are clean ([`clean_path`]): from the root, `/` first, no `.`, `..` or empty parts.
//! A file is written in place, after the one that was there is removed: a power loss can leave
//! it cut short, and a tree half unpacked. Send it again.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use exynos_5410_ext4::ext4_rs::{self, BlockDevice, Ext4, Kind};

/// Written in pieces, so a transaction may commit between them.
const PIECE: usize = 256 * 1024;

/// Why something was not done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The archive is damaged, or holds a name that is no path below the root.
    Archive(crate::archive::Error),
    /// A path that names nothing below the root, or the root where a file or a directory to
    /// remove is meant.
    BadPath,
    Fs(ext4_rs::Error),
}

impl From<crate::archive::Error> for Error {
    fn from(error: crate::archive::Error) -> Self {
        Self::Archive(error)
    }
}

impl From<ext4_rs::Error> for Error {
    fn from(error: ext4_rs::Error) -> Self {
        Self::Fs(error)
    }
}

/// A path given by a request as the file system takes it: from the root, without `.`, `..` or
/// empty parts. `Some("/")` for the root itself.
pub fn clean_path(path: &str) -> Option<String> {
    let mut clean = String::new();
    for part in path.split('/') {
        match part {
            "" | "." => continue,
            ".." => return None,
            part if part.contains('\0') => return None,
            part => {
                clean.push('/');
                clean.push_str(part);
            }
        }
    }
    if clean.is_empty() {
        clean.push('/');
    }
    (clean.len() <= crate::archive::PATH_MAX + 1).then_some(clean)
}

/// Makes the directory at `path` (clean, see [`clean_path`]) and every one above it that is
/// not there: how many it made. A file in the way is `NotDir`.
pub(crate) async fn make_directories<D: BlockDevice>(fs: &mut Ext4<D>, path: &str) -> Result<u32, Error> {
    let mut made = 0;
    let ends = path.match_indices('/').map(|(at, _)| at).skip(1).chain(core::iter::once(path.len()));
    for end in ends.filter(|&end| end > 1) {
        let directory = &path[..end];
        match fs.lookup(directory).await? {
            Some(ino) if fs.metadata(ino).await?.kind == Kind::Dir => {}
            Some(_) => return Err(Error::Fs(ext4_rs::Error::NotDir)),
            None => {
                fs.mkdir(directory).await?;
                made += 1;
            }
        }
    }
    Ok(made)
}

/// Makes the file at `path` (clean) hold `data`, in a directory that is there. A directory of
/// that name is `IsDir`: a file never replaces a directory.
async fn replace_file<D: BlockDevice>(fs: &mut Ext4<D>, path: &str, data: &[u8]) -> Result<(), Error> {
    if let Some(ino) = fs.lookup(path).await? {
        if fs.metadata(ino).await?.kind == Kind::Dir {
            return Err(Error::Fs(ext4_rs::Error::IsDir));
        }
        fs.remove(path).await?;
    }
    let ino = fs.create(path).await?;
    for (index, piece) in data.chunks(PIECE).enumerate() {
        if fs.write_at(ino, (index * PIECE) as u64, piece).await? != piece.len() {
            return Err(Error::Fs(ext4_rs::Error::NoSpace));
        }
    }
    Ok(())
}

/// The directory `path` (clean) is in.
pub(crate) fn parent(path: &str) -> &str {
    &path[..path.rfind('/').unwrap_or(0).max(1)]
}

/// What [`unpack`] did.
#[derive(Clone, Copy, Debug, Default)]
pub struct Unpacked {
    pub files: u32,
    /// Directories made; the ones already there are not counted.
    pub directories: u32,
    /// The files' bytes.
    pub bytes: u64,
    /// Entries left out: links and devices, which this file system has none of.
    pub skipped: u32,
}

/// Unpacks the tar archive `tar` below `base` (clean; `/` for the root): its directories made,
/// with the ones above them, its files written over the ones that are there. What the archive
/// does not name stays as it is. Stops at the first entry that fails, with what came before it
/// written.
pub async fn unpack<D: BlockDevice>(fs: &mut Ext4<D>, tar: &[u8], base: &str) -> Result<Unpacked, Error> {
    {
        let mut done = Unpacked::default();
        done.directories += make_directories(fs, base).await?;
        let base = base.trim_end_matches('/');
        for entry in crate::archive::Tar::new(tar) {
            let entry = entry?;
            let path = format!("{}/{}", base, entry.path);
            let path = if path.is_empty() { "/" } else { path.as_str() };
            match entry.kind {
                crate::archive::Kind::Directory => done.directories += make_directories(fs, path).await?,
                crate::archive::Kind::File => {
                    // An archive need not list a file's directories before it.
                    done.directories += make_directories(fs, parent(path)).await?;
                    replace_file(fs, path, entry.data).await?;
                    done.files += 1;
                    done.bytes += entry.data.len() as u64;
                }
                crate::archive::Kind::Other(_) => done.skipped += 1,
            }
        }
        fs.sync().await?;
        Ok(done)
    }
}

/// Makes the file at `path` (clean) hold `data`, making its directories if needed.
pub async fn put<D: BlockDevice>(fs: &mut Ext4<D>, path: &str, data: &[u8]) -> Result<(), Error> {
    if path == "/" {
        return Err(Error::BadPath);
    }
    make_directories(fs, parent(path)).await?;
    replace_file(fs, path, data).await?;
    Ok(fs.sync().await?)
}

/// Makes the directory at `path` (clean) and the ones above it.
pub async fn make_directory<D: BlockDevice>(fs: &mut Ext4<D>, path: &str) -> Result<(), Error> {
    make_directories(fs, path).await?;
    Ok(fs.sync().await?)
}

/// Removes the file, or the empty directory, at `path` (clean).
pub async fn delete<D: BlockDevice>(fs: &mut Ext4<D>, path: &str) -> Result<(), Error> {
    if path == "/" {
        return Err(Error::BadPath);
    }
    fs.remove(path).await?;
    Ok(fs.sync().await?)
}

/// What is at `path` (clean), as text of at most about `room` bytes: a file's size, or a
/// directory's entries, a line each, directories with a `/` after the name, files with their
/// size.
pub async fn describe<D: BlockDevice>(fs: &mut Ext4<D>, path: &str, room: usize) -> Result<String, Error> {
    use core::fmt::Write;
    {
        let ino = fs.lookup(path).await?.ok_or(Error::Fs(ext4_rs::Error::NotFound))?;
        let mut text = String::new();
        let metadata = fs.metadata(ino).await?;
        if metadata.kind != Kind::Dir {
            let _ = writeln!(text, "{}: a file of {} bytes", path, metadata.size);
            return Ok(text);
        }
        let mut entries = Vec::new();
        fs.read_dir(ino, |entry| {
            entries.push((String::from_utf8_lossy(entry.name).into_owned(), entry.ino, entry.kind));
            true
        })
        .await?;
        entries.sort_by(|a, b| a.0.cmp(&b.0));
        let count = entries.len();
        for (shown, (name, ino, kind)) in entries.into_iter().enumerate() {
            if text.len() + name.len() + 48 > room {
                let _ = writeln!(text, "... and {} more", count - shown);
                break;
            }
            let _ = match kind {
                Kind::Dir => writeln!(text, "{}/", name),
                _ => writeln!(text, "{}\t{}", name, fs.metadata(ino).await?.size),
            };
        }
        if count == 0 {
            let _ = writeln!(text, "{}: an empty directory", path);
        }
        Ok(text)
    }
}
