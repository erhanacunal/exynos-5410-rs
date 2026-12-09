#!/usr/bin/env python3
"""Takes gpsd's start-up out of a `gps_bridge.py` log, for `gps_test` to send itself.

What `gpsd` sends between the boot ROM and its first search request (class 6) is the same in
every run (docs/gps.md, "Start-up"), but for one RPC, 0.9, which sends back the chip's 16.3
(its RTC capture): `gps_test` puts the chip's in. Also kept: the RPCs `gpsd` sends once a second
while searching (4.10).

Written (`firmware/gps/startup.bin`, ignored: gpsd's data, as the patch):
  b"GPSSTART", u32 packets, then each: u8 flags (bit 0 reliable), u16 length, payload;
  then u16 length, the once-a-second payload. Little-endian.
"""
import argparse
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gps_log import Frames, rpcs  # noqa: E402


def host_packets(path):
    """The host's packets after the boot ROM: (seconds, flags, payload)."""
    frames = Frames()
    in_rom = True
    out = []
    for line in open(path):
        t, way, hexed = line.split()
        if way == 'P':
            if out:
                break
            continue
        if way != '>':
            continue
        data = bytes.fromhex(hexed)
        if in_rom:
            at = data.find(b'\xe0\x00')
            if at < 0:
                continue
            data, in_rom = data[at:], False
        for packet in frames.push(data):
            body = packet[:-1]
            flags = body[1]
            at = 2 + bin(flags & 0x1F).count('1')
            out.append((float(t), flags, body[at:]))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('log')
    p.add_argument('-o', '--out', default=os.path.join(os.path.dirname(__file__), '..', 'firmware', 'gps', 'startup.bin'))
    args = p.parse_args()
    packets = host_packets(args.log)
    start = []
    periodic = b''
    for t, flags, payload in packets:
        calls = list(rpcs(payload))
        if any(c == 6 for c, _, _ in calls):
            break
        if flags & 0x02 and not payload:
            continue  # an ack
        start.append((flags & 1, payload))
    for t, flags, payload in packets:
        calls = list(rpcs(payload))
        if calls and all((c, m) == (4, 10) for c, m, _ in calls):
            periodic = payload
            break
    echo = sum(1 for _, payload in start for c, m, a in rpcs(payload) if (c, m) == (0, 9) and len(a) == 26)
    if echo != 1 or not periodic:
        sys.exit('not a start-up as known: %d echoes, periodic %r' % (echo, periodic))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'wb') as f:
        f.write(b'GPSSTART' + struct.pack('<I', len(start)))
        for reliable, payload in start:
            f.write(struct.pack('<BH', reliable, len(payload)) + payload)
        f.write(struct.pack('<H', len(periodic)) + periodic)
    size = sum(len(p) for _, p in start)
    print('%s: %d packets, %d bytes, %d RPCs; once a second %d bytes' % (
        args.out, len(start), size, sum(len(list(rpcs(p))) for _, p in start), len(periodic)))


if __name__ == '__main__':
    main()
