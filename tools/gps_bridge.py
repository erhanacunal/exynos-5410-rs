#!/usr/bin/env python3
"""The phone's GPS chip for Samsung's `gpsd` run on a PC, to watch what it says to the chip.

`gps_test`'s bridge (key `B`) passes the console's bytes to UART1 and back. Two halves:

  pty    (Linux / WSL, where gpsd runs): python3 gps_bridge.py pty
         then gpsd under qemu-arm with PortName = the pty's link, GpioNStdbyPath = --power.
  serial (Windows, holds the console):  python gps_bridge.py serial --port COM8
         (WSL2's ports are on Windows' localhost: the default --host)

The serial half sends `B`, waits for the bridge, then passes bytes between the console and a
TCP connection to the pty half. The pty half waits for it, and makes a pty for gpsd (linked at --link), mirrors what gpsd writes
into the power file as the bridge's power escapes, and logs every byte with its time, both
ways, to --log (`>` to the chip, `<` from it); `gps_log.py` decodes such a log.
"""
import argparse
import os
import select
import socket
import sys
import time

ESC = 0xA5
ESC_LITERAL, ESC_OFF, ESC_ON, ESC_LEAVE = 0, 1, 2, 3


def serial_half(args):
    import serial  # pyserial

    port = serial.Serial(args.port, 115200, timeout=0)
    port.reset_input_buffer()
    port.write(b'B')
    seen = b''
    deadline = time.time() + 5
    while b'=== bridge ===\n' not in seen.replace(b'\r', b''):
        if time.time() > deadline:
            sys.exit('no bridge: is gps_test running? (%r)' % seen[-200:])
        seen += port.read(4096)
    tail = seen.replace(b'\r', b'').split(b'=== bridge ===\n', 1)[1]
    conn = socket.create_connection((args.host, args.tcp))
    print('bridge up, connected', flush=True)
    conn.setblocking(False)
    if tail:
        conn.sendall(tail)
    try:
        while True:
            data = port.read(4096)
            if data:
                conn.sendall(data)
            try:
                data = conn.recv(4096)
                if not data:
                    break
                port.write(data)
            except BlockingIOError:
                pass
            except ConnectionError:
                break
            if not data:
                time.sleep(0.0005)
    finally:
        port.write(bytes([ESC, ESC_LEAVE]))
        time.sleep(0.2)
        print(port.read(4096).decode('ascii', errors='replace').replace('\ufffd', '?'))


def pty_half(args):
    import pty
    import tty

    master, slave = pty.openpty()
    tty.setraw(slave)
    if os.path.lexists(args.link):
        os.remove(args.link)
    os.symlink(os.ttyname(slave), args.link)
    with open(args.power, 'w') as f:
        f.write('0\n')
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('0.0.0.0', args.tcp))
    server.listen(1)
    print('pty', os.ttyname(slave), 'at', args.link, '; waiting on port', args.tcp, flush=True)
    conn, _ = server.accept()
    print('serial half connected', flush=True)
    log = open(args.log, 'w')
    t0 = time.time()
    power = None

    def note(way, data):
        log.write('%.6f %s %s\n' % (time.time() - t0, way, data.hex()))
        log.flush()

    while True:
        try:
            with open(args.power) as f:
                now = f.read().strip()[:1]
        except OSError:
            now = power
        if now in ('0', '1') and now != power:
            power = now
            conn.sendall(bytes([ESC, ESC_ON if now == '1' else ESC_OFF]))
            note('P', now.encode())
        ready, _, _ = select.select([master, conn], [], [], 0.005)
        if master in ready:
            try:
                data = os.read(master, 4096)
            except OSError:
                data = b''
            if data:
                note('>', data)
                conn.sendall(data.replace(bytes([ESC]), bytes([ESC, ESC_LITERAL])))
        if conn in ready:
            data = conn.recv(4096)
            if not data:
                break
            note('<', data)
            os.write(master, data)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('half', choices=['serial', 'pty'])
    p.add_argument('--port', default='COM8', help='serial: the phone\'s console')
    p.add_argument('--tcp', type=int, default=5410, help='the TCP port between the halves')
    p.add_argument('--host', default='127.0.0.1', help='serial: where the pty half runs')
    p.add_argument('--link', default='/tmp/s4gps/tty', help='pty: the link gpsd opens')
    p.add_argument('--power', default='/tmp/s4gps/pwr', help='pty: the file gpsd writes 0 / 1 into')
    p.add_argument('--log', default='/tmp/s4gps/bridge.log', help='pty: every byte, both ways')
    args = p.parse_args()
    serial_half(args) if args.half == 'serial' else pty_half(args)


if __name__ == '__main__':
    main()
