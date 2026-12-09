#!/usr/bin/env python3
"""Decodes a `gps_bridge.py` log: what `gpsd` said to the phone's GPS chip and what it answered.

Each line of the log: seconds, `>` (to the chip) / `<` (from it) / `P` (power), hex bytes.
Printed: the boot ROM's commands (patch blocks summed up), then the packets each way
(`E0 00 ... E0 01`, as `drivers::gps::frame`): sequence, flags, the header's fields, payload.
"""
import argparse

FLAG_NAMES = ['f0', 'ack', 'nack', 'lost', 'garbage']


def crc8(data):
    crc = 0
    for x in data:
        crc ^= x
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Frames:
    """Bytes of one direction into packets."""

    def __init__(self):
        self.inside = None
        self.escape = False

    def push(self, data):
        out = []
        for x in data:
            if self.escape:
                self.escape = False
                if x == 0x00:
                    self.inside = bytearray()
                elif x == 0x01 and self.inside is not None:
                    out.append(bytes(self.inside))
                    self.inside = None
                elif self.inside is not None:
                    self.inside.append({2: 0xE0, 3: 0x11, 4: 0x13}.get(x, x))
            elif x == 0xE0:
                self.escape = True
            elif self.inside is not None:
                self.inside.append(x)
        return out


def rpcs(payload):
    """A payload's RPCs: (class, method, arguments), as gpsd's transaction builder writes them
    (0x20f688): the length's low byte, the class in bits 0-4 with the length's bits 8-9 in 6-7
    and 10 in 5, the method, the arguments."""
    out = []
    while len(payload) >= 3:
        n = payload[0] | (payload[1] & 0xC0) << 2 | (payload[1] & 0x20) << 5
        out.append((payload[1] & 0x1F, payload[2], payload[3:3 + n]))
        payload = payload[3 + n:]
    if payload:
        out.append((None, None, payload))
    return out


def describe(packet, summary=None):
    if len(packet) < 3:
        return 'short %s' % packet.hex(' ')
    body, crc = packet[:-1], packet[-1]
    ok = crc8(body) == ((crc << 4 | crc >> 4) & 0xFF)
    seq, flags = body[0], body[1]
    at = 2
    fields = []
    for bit, name in enumerate(FLAG_NAMES):
        if flags & (1 << bit) and at < len(body):
            fields.append('%s=%d' % (name, body[at]))
            at += 1
    payload = body[at:]
    head = '%sseq %3d flags %02x %-14s' % ('' if ok else 'BAD CRC ', seq, flags, ' '.join(fields))
    calls = ['%s.%s(%d) %s' % (c, m, len(a), a[:24].hex(' ')) for c, m, a in rpcs(payload)]
    if summary is not None:
        for c, m, a in rpcs(payload):
            summary[(c, m)] = summary.get((c, m), 0) + 1
    return head + ('\n' + ' ' * 31).join(calls)


def bri(data):
    """The boot ROM's commands in `data` (to the chip) or answers: (lines, rest, left the ROM:
    `rest` then the packets', else an unfinished command's)."""
    lines = []
    blocks = 0
    while data:
        if data[0] == 0x80:
            n = 1
            while n < len(data) and data[n] == 0x80:
                n += 1
            lines.append('autobaud x%d' % n)
            data = data[n:]
            continue
        if data[0] == 0xE0:
            return lines + (['  (%d chunks of patch)' % blocks] if blocks else []), data, True
        if data[0] == 0xFF:
            n = 6
        elif data[0] == 0xFE and len(data) > 1 and data[1]:
            n = 10 + 4 * data[1]
        else:
            n = 10
        if len(data) < n:
            break
        c, data = data[:n], data[n:]
        if c[0] == 0xFE and c[1] and len(c) > 8:
            blocks += 1
            continue
        if blocks:
            lines.append('  (%d chunks of patch)' % blocks)
            blocks = 0
        lines.append(c.hex(' '))
    if blocks:
        lines.append('  (%d chunks of patch)' % blocks)
    return lines, data, False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('log')
    p.add_argument('--raw', action='store_true', help='the bytes too')
    args = p.parse_args()
    frames = {'>': Frames(), '<': Frames()}
    in_rom = {'>': True, '<': True}
    rest = {'>': b'', '<': b''}
    names = {'>': 'host', '<': 'chip'}
    summary = {'>': {}, '<': {}}
    for line in open(args.log):
        t, way, hexed = line.split()
        data = bytes.fromhex(hexed)
        if way == 'P':
            print('%10s  power %s' % (t, data.decode()))
            in_rom = {'>': True, '<': True}
            rest = {'>': b'', '<': b''}
            frames = {'>': Frames(), '<': Frames()}
            continue
        if args.raw:
            print('%10s %s raw %s' % (t, names[way], data.hex(' ')))
        if in_rom[way]:
            lines, data, left = bri(rest[way] + data)
            for text in lines:
                print('%10s %s rom %s' % (t, names[way], text))
            if left:
                in_rom[way] = False
            else:
                rest[way], data = data, b''
        for packet in frames[way].push(data):
            print('%10s %s %s' % (t, names[way], describe(packet, summary[way])))
    for way in '><':
        print('%s: %s' % (names[way], ', '.join('%s.%s x%d' % (c, m, k) for (c, m), k in sorted(summary[way].items(), key=str))))


if __name__ == '__main__':
    main()
