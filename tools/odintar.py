#!/usr/bin/env python3
"""Packs images into a tar that Odin flashes from its AP (PDA) slot.

    python tools/odintar.py -o uart_boot.tar.md5 boot.img

Odin takes a plain POSIX ustar archive whose members are named after the partitions' files
(`boot.img` goes to BOOT). With an output name ending in `.md5`, the MD5 of the tar is appended
as a text line, `<md5>  <name without .md5>\\n`, which Odin checks before flashing.

Heimdall needs none of this: `heimdall flash --BOOT boot.img`.
"""

import argparse
import hashlib
import io
import os
import sys
import tarfile


def build(paths):
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w", format=tarfile.USTAR_FORMAT) as tar:
        for path in paths:
            info = tar.gettarinfo(path, arcname=os.path.basename(path))
            info.uid = info.gid = 0
            info.uname = info.gname = ""
            info.mode = 0o644
            with open(path, "rb") as file:
                tar.addfile(info, file)
    return buffer.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("-o", "--output", required=True, help="the .tar or .tar.md5 to write")
    parser.add_argument("images", nargs="+", help="images, named as Odin expects (boot.img)")
    args = parser.parse_args()
    for path in args.images:
        if not os.path.isfile(path):
            sys.exit(f"odintar: no such file: {path}")
    data = build(args.images)
    if args.output.endswith(".md5"):
        name = os.path.basename(args.output)[: -len(".md5")]
        data += f"{hashlib.md5(data).hexdigest()}  {name}\n".encode()
    with open(args.output, "wb") as file:
        file.write(data)
    print(f"odintar: {args.output}, {len(data)} bytes")


if __name__ == "__main__":
    main()
