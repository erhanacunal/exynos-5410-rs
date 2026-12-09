#!/usr/bin/env python3
"""Takes the GPS chip's ROM patch out of the GT-I9500's stock `gpsd` (`/system/bin/gpsd`).

The BCM47521's boot ROM is patched by `gpsd` before anything else (`docs/gps.md`); the patch
is Broadcom's, inside `gpsd`, so it is not in this repository. This script reads it out of the
`gpsd` it is given and writes it where `gps_test` includes it:

    gps_patch.py GPSD [-o firmware/gps/47521_A0.bin]

Only the one `gpsd` read in Ghidra is known (its SHA-256 below: I9500XXUHOH6's); another is
refused. Its segment table (Ghidra 0x3aff00, file 0x39ef00: 16 bytes a segment, bank, address,
data pointer, size) holds three patches one after another: five segments (46 KB), three
(0x3aff50: 10.8 KB), two. For this chip (boot ROM version 0x30020005 with the 47521 RF type)
`gpsd` loads the three, as its traffic shows (`gps_bridge.py`): bank 0 0x7000 and 0x7FEC,
bank 1 0x8000. (The five load as well, every block's check right, but then the chip's
acquisition asserts at its first GLONASS search.)

Output: each segment as bank (1 byte), 3 zero bytes, address (4 bytes LE), size (4 bytes LE),
then its bytes; after a magic "GPSPATCH" and the segment count (4 bytes LE).

Get `gpsd` from a system image with e.g. `debugfs -R 'dump /bin/gpsd gpsd' system.img`.
"""

import argparse
import hashlib
import os
import struct
import sys

SHA256 = "1d6e6e7d16bde906e6c3851d2f432067726a61cf99c5729eca1be2b8a522340d"
# The two LOAD segments: (file offset, virtual address, size). Ghidra's addresses are these
# virtual addresses + 0x10000 (it loads the PIE there).
LOADS = [(0x0, 0x0, 0x39CE00), (0x39D848, 0x39E848, 0x1B084)]
TABLE_47521_A0 = 0x39FF50  # virtual address: the table's second patch
SEGMENTS = 3
MAGIC = b"GPSPATCH"


def file_offset(va, size):
    for offset, start, length in LOADS:
        if start <= va and va + size <= start + length:
            return offset + va - start
    raise ValueError(f"address {va:#x} not in the file")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("gpsd")
    parser.add_argument("-o", "--output", default=os.path.join(os.path.dirname(__file__), "..", "firmware", "gps", "47521_A0.bin"))
    args = parser.parse_args()

    data = open(args.gpsd, "rb").read()
    digest = hashlib.sha256(data).hexdigest()
    if digest != SHA256:
        sys.exit(f"error: not the gpsd this was read from (SHA-256 {digest})")

    out = bytearray(MAGIC + struct.pack("<I", SEGMENTS))
    table = file_offset(TABLE_47521_A0, SEGMENTS * 16)
    for index in range(SEGMENTS):
        bank, address, pointer, size = struct.unpack_from("<B3xIII", data, table + index * 16)
        start = file_offset(pointer, size)
        print(f"segment {index}: bank {bank} address {address:#06x} size {size}")
        out += struct.pack("<B3xII", bank, address, size) + data[start:start + size]

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "wb") as f:
        f.write(out)
    print(f"{args.output}: {len(out)} bytes")


if __name__ == "__main__":
    main()
