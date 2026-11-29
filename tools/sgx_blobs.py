"""Extracts the SGX544MP3's microkernel and PDS/USE programs from the stock libsrv_init.so,
and the PDS program templates the render path needs from libsrv_um.so.

The blobs are proprietary: they are written to firmware/sgx/ (ignored by git), never into the
repository. Run it on the phone's own firmware:

    python -I tools/sgx_blobs.py <path to vendor/lib/libsrv_init.so> [--out firmware/sgx]
    python -I tools/sgx_blobs.py <path to vendor/lib/libsrv_um.so> [--out firmware/sgx]

Each symbol is found in the ELF's symbol table and copied from its section, so the script
does not depend on one build's addresses. It refuses a file whose symbols do not have the
sizes of the build read for docs/gpu-srvinit.md and docs/gpu-render.md (SGX544 revision 115, three cores), since
the patch offsets in that document hold only for it. A manifest (manifest.txt) lists each
file's size and SHA-256 (manifest.txt for libsrv_init.so, manifest-srv_um.txt for
libsrv_um.so).
"""

import argparse
import hashlib
import pathlib
import struct
import sys

# Symbol, size in the build docs/gpu-srvinit.md describes.
BLOBS = [
    ("pbuKernelProgram", 0x12120),
    ("pbSlaveuKernelProgram", 0x2BE0),
    ("g_pui32PDSUKERNEL_INIT_PRIM1", 0x18),
    ("g_pui32PDSUKERNEL_INIT_SEC", 0x38),
    ("g_pui32PDSUKERNEL_INIT_PRIM2", 0x18),
    ("g_pui32PDSUKERNEL_EVENTS", 0x134),
    ("g_pui32PDSSLAVE_UKERNEL_EVENTS", 0x44),
    ("g_pui32PDSUKERNEL_LB", 0x9C),
    ("pbUSEProgramVDMContextStore", 0x120),
    ("g_pui32PDSVDMCONTEXT_STORE", 0x18),
    ("pbUSEProgramTAStateRestore", 0x78),
    ("g_pui32PDSTASTATERESTORE", 0x2C),
    ("pbUSEProgramTASARestore", 0x10),
    ("g_pui32PDSTASARESTORE", 0xAC),
    ("aui32ClipperBugVDMStream", 0x28),
    ("aui32ClipperBugPDSProgram", 0xF0),
    ("pbuClipperBugUSEProgram", 0x140),
]

# From libsrv_um.so: the pixel event (end of tile / end of render) PDS program template.
BLOBS_UM = [
    ("g_pui32PDSPixelEvent", 0x64),
]

# Library name -> (symbols, manifest file).
LIBRARIES = {
    "libsrv_init.so": (BLOBS, "manifest.txt"),
    "libsrv_um.so": (BLOBS_UM, "manifest-srv_um.txt"),
}


def sections(elf):
    """The section headers: list of (name, type, addr, offset, size)."""
    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        sys.exit("not a 32-bit little-endian ELF")
    shoff, = struct.unpack_from("<I", elf, 0x20)
    shentsize, shnum, shstrndx = struct.unpack_from("<HHH", elf, 0x2E)
    raw = [struct.unpack_from("<IIIIIIIIII", elf, shoff + i * shentsize) for i in range(shnum)]
    names = raw[shstrndx]
    def name(off):
        start = names[4] + off
        return elf[start:elf.index(b"\0", start)].decode()
    return [(name(r[0]), r[1], r[3], r[4], r[5], r) for r in raw]


def symbols(elf, secs):
    """Symbol name -> (value, size, section index), from .symtab (or .dynsym)."""
    table = {}
    for wanted in (".dynsym", ".symtab"):
        for sec in secs:
            if sec[0] != wanted:
                continue
            raw = sec[5]
            link = secs[raw[6]]
            strtab = link[3]
            for i in range(sec[4] // 16):
                st_name, value, size, _info, _other, shndx = struct.unpack_from("<IIIBBH", elf, sec[3] + i * 16)
                start = strtab + st_name
                name = elf[start:elf.index(b"\0", start)].decode(errors="replace")
                if name:
                    table[name] = (value, size, shndx)
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("library", type=pathlib.Path)
    parser.add_argument("--out", type=pathlib.Path, default=pathlib.Path("firmware/sgx"))
    args = parser.parse_args()

    elf = args.library.read_bytes()
    secs = sections(elf)
    syms = symbols(elf, secs)

    if args.library.name not in LIBRARIES:
        sys.exit(f"{args.library.name}: expected one of {', '.join(LIBRARIES)}")
    blobs, manifest_name = LIBRARIES[args.library.name]
    out = []
    for name, size in blobs:
        if name not in syms:
            sys.exit(f"{name}: not in the symbol table")
        value, sym_size, shndx = syms[name]
        if sym_size != size:
            sys.exit(f"{name}: {sym_size:#x} bytes, expected {size:#x}: another build")
        _, sh_type, addr, offset, sec_size, _ = secs[shndx]
        if sh_type == 8 or not addr <= value <= value + size <= addr + sec_size:
            sys.exit(f"{name}: not inside its section's data")
        out.append((name, elf[offset + value - addr:offset + value - addr + size]))

    args.out.mkdir(parents=True, exist_ok=True)
    manifest = [f"# from {args.library.name}, {len(elf)} bytes, SHA-256 {hashlib.sha256(elf).hexdigest()}"]
    for name, data in out:
        (args.out / f"{name}.bin").write_bytes(data)
        manifest.append(f"{name}.bin {len(data):#x} {hashlib.sha256(data).hexdigest()}")
        print(f"{name}.bin: {len(data):#x} bytes")
    (args.out / manifest_name).write_text("\n".join(manifest) + "\n")
    print(f"{len(out)} files in {args.out}")


if __name__ == "__main__":
    main()
