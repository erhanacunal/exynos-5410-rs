#!/usr/bin/env python3
"""Sends an application image to `uart_boot` on the phone, which runs it from RAM.

The file is a `make bin` output, `<app>.bin`; a `boot.img` is taken too, its Android header
skipped. The wire format is in uart_boot/src/main.rs. Progress and the phone's answers go to
stderr. Needs pyserial (`pip install pyserial`).

    uartboot.py --port COM5 IMAGE              send, then exit (frees the port for other tools)
    uartboot.py --port COM5 --monitor IMAGE    send, then print what the phone says and send it
                                               what is typed, a key at a time (Ctrl-C or Ctrl-] ends)
    uartboot.py --port COM5 --monitor          the monitor alone (after tools/httpboot.py)
    uartboot.py --port COM5 --wait 30 IMAGE    wait up to 30 s for uart_boot: start the script,
                                               then power on or restart the phone
    uartboot.py --port /dev/ttyUSB0 IMAGE      the same on Linux

The console is UART2 at 115200 8N1, on the micro-USB port through a UART jig (619 kOhm between
ID and ground) and a 1.8 V-3.3 V USB serial adapter.

The header goes out when uart_boot prints its banner, not blindly: bytes sent while SBOOT runs
could reach its own console. --debug prints every byte received.
"""

import argparse
import os
import struct
import sys
import time
import zlib

MAGIC = b"EXYNBOOT"
ANDROID_MAGIC = b"ANDROID!"
ZIMAGE_MAGIC_OFFSET = 0x24
ZIMAGE_MAGIC = 0x016F2818
CHUNK = 1024
ANSWER_TIMEOUT_S = 5.0
# With --wait: how long the first header gets before waiting for uart_boot's banner.
FIRST_TRY_S = 1.2
# uart_boot's lines that say it now listens for a header.
READY_LINES = ["send a .bin", "waiting again"]
DEBUG = False


def log(text):
    sys.stderr.write(text + "\r\n")
    sys.stderr.flush()


def load(path):
    with open(path, "rb") as file:
        data = file.read()
    if data.startswith(ANDROID_MAGIC):
        # boot_img_hdr: kernel_size at 8, page_size at 36; the kernel starts one page in.
        kernel_size, = struct.unpack_from("<I", data, 8)
        page_size, = struct.unpack_from("<I", data, 36)
        data = data[page_size:page_size + kernel_size]
        log("uartboot: boot.img, kernel of %d bytes" % len(data))
    if len(data) < ZIMAGE_MAGIC_OFFSET + 4 or struct.unpack_from("<I", data, ZIMAGE_MAGIC_OFFSET)[0] != ZIMAGE_MAGIC:
        raise SystemExit("uartboot: %s is not an image of ours (no zImage magic)" % path)
    return data


class SerialLink:
    """A port opened through pyserial: COMx on Windows, /dev/tty* on Linux."""

    def __init__(self, port, baud):
        try:
            import serial
        except ImportError:
            raise SystemExit("uartboot: needs pyserial: pip install pyserial")
        self.port = serial.Serial()
        self.port.port = port
        self.port.baudrate = baud
        self.port.timeout = 0
        # Set before open, so the lines never pulse: some USB adapters wire DTR/RTS to reset.
        self.port.dtr = False
        self.port.rts = False
        try:
            self.port.open()
        except serial.SerialException as error:
            raise SystemExit("uartboot: cannot open %s: %s" % (port, error))
        self.port.reset_input_buffer()
        self.pending = b""
        self.heard = 0

    def write(self, data):
        self.port.write(data)

    def read(self, timeout):
        """Up to 256 bytes, or b"" after `timeout` seconds without any."""
        end = time.monotonic() + timeout
        while True:
            waiting = self.port.in_waiting
            if waiting:
                return self.port.read(min(waiting, 256))
            if time.monotonic() >= end:
                return b""
            time.sleep(0.005)

    def close(self):
        self.port.close()


def answer(link, wanted, timeout):
    """Reads the phone's lines until one holds a word of `wanted`; returns it, or None.

    Bytes after that line stay on the link for the next call.
    """
    end = time.monotonic() + timeout
    pending = link.pending
    try:
        while True:
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                text = line.decode("ascii", "replace").strip()
                if text:
                    log(text)
                for word in wanted:
                    if word in text:
                        return word
            if time.monotonic() >= end:
                return None
            chunk = link.read(max(0.0, end - time.monotonic()))
            if not chunk:
                return None
            link.heard += len(chunk)
            if DEBUG:
                log("uartboot: rx %r" % chunk)
            pending += chunk
    finally:
        link.pending = pending


def no_answer(link):
    if link.heard == 0:
        hint = ("nothing at all came from the phone. Is uart_boot in the BOOT partition, the "
                "jig plugged in and the port right? Use --wait 30 and then restart the phone")
    else:
        last = link.pending.decode("ascii", "replace").strip()
        hint = "the phone sent %d bytes, but not uart_boot's answer%s" % (
            link.heard, (": last %r" % last[-80:]) if last else "")
    raise SystemExit("uartboot: no answer from uart_boot; " + hint)


def send(link, path, baud, wait=0.0):
    data = load(path)
    crc = zlib.crc32(data) & 0xFFFFFFFF
    log("uartboot: %s, %d bytes, CRC %08x" % (os.path.basename(path), len(data), crc))
    header = MAGIC + struct.pack("<II", len(data), crc)
    # uart_boot may be sitting there waiting already: it answers at once.
    link.write(header)
    got = answer(link, ["receiving", "ERROR"], FIRST_TRY_S if wait > 0 else ANSWER_TIMEOUT_S)
    if got != "receiving" and wait > 0:
        log("uartboot: waiting up to %.0f s for uart_boot; power on or restart the phone" % wait)
        end = time.monotonic() + wait
        while got != "receiving":
            remaining = end - time.monotonic()
            if remaining <= 0:
                break
            got = answer(link, ["receiving", "ERROR"] + READY_LINES, remaining)
            if got is None:
                break
            if got in READY_LINES:
                link.write(header)
                got = answer(link, ["receiving", "ERROR"], ANSWER_TIMEOUT_S)
    if got != "receiving":
        no_answer(link)
    begin = time.monotonic()
    for offset in range(0, len(data), CHUNK):
        link.write(data[offset:offset + CHUNK])
        if offset // CHUNK % 16 == 0:
            sys.stderr.write("\ruartboot: %d of %d bytes" % (offset, len(data)))
            sys.stderr.flush()
    # The port's output queue drains at the line's rate: wait for the phone's verdict.
    seconds = len(data) * 10 / baud
    result = answer(link, ["CRC OK", "ERROR"], seconds + ANSWER_TIMEOUT_S)
    log("\nuartboot: sent in %.1f s" % (time.monotonic() - begin))
    if result != "CRC OK":
        raise SystemExit("uartboot: the phone did not take the image")


QUIT_KEY = b"\x1d"  # Ctrl-]


class Keyboard:
    """Keys typed in the console, one at a time and without echo; Enter is sent as CR.

    Windows: msvcrt. Elsewhere: the terminal in cbreak mode (Ctrl-C still interrupts) while the
    monitor runs, restored afterwards. Not a terminal (input redirected): no keys."""

    def __init__(self):
        self.windows = os.name == "nt"
        self.saved = None
        self.active = sys.stdin.isatty()
        if self.active and not self.windows:
            import termios
            import tty
            self.saved = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())

    def read(self):
        """The bytes typed since the last call, b"" if none."""
        if not self.active:
            return b""
        keys = b""
        if self.windows:
            import msvcrt
            while msvcrt.kbhit():
                key = msvcrt.getwch()
                if key in ("\x00", "\xe0"):  # arrow and function keys: skip both halves
                    msvcrt.getwch()
                    continue
                keys += key.encode("utf-8")
        else:
            import select
            while select.select([sys.stdin], [], [], 0)[0]:
                key = os.read(sys.stdin.fileno(), 1)
                if not key:
                    self.active = False
                    break
                keys += key
        return keys.replace(b"\n", b"\r")

    def close(self):
        if self.saved is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self.saved)


def monitor(link):
    """Copies what the phone sends to stdout and the keys typed to the phone, until Ctrl-C or
    Ctrl-]."""
    keyboard = Keyboard()
    if keyboard.active:
        log("uartboot: monitoring, keys go to the phone, Ctrl-C or Ctrl-] to quit")
    else:
        log("uartboot: monitoring, Ctrl-C to quit")
    out = sys.stdout.buffer
    try:
        if link.pending:
            out.write(link.pending)
            link.pending = b""
        while True:
            keys = keyboard.read()
            if QUIT_KEY in keys:
                keys = keys[:keys.index(QUIT_KEY)]
                if keys:
                    link.write(keys)
                break
            if keys:
                link.write(keys)
            chunk = link.read(0.02)
            if chunk:
                out.write(chunk)
                out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        keyboard.close()


def main():
    parser = argparse.ArgumentParser(description="Send an application image to uart_boot.")
    parser.add_argument("--port", "-p", required=True, help="serial port (COM5, /dev/ttyUSB0)")
    parser.add_argument("--baud", "-b", type=int, default=115200, help="baud rate (default 115200, as SBOOT sets it)")
    parser.add_argument("--monitor", "-m", action="store_true", help="afterwards, print the phone's output and send it the keys typed")
    parser.add_argument("--wait", "-w", type=float, default=0.0, metavar="SECONDS",
                        help="wait this long for uart_boot to start (power on or restart the phone meanwhile)")
    parser.add_argument("--debug", "-d", action="store_true", help="print every byte received")
    parser.add_argument("image", nargs="?", help="<app>.bin or boot.img; without one, --monitor alone")
    args = parser.parse_args()
    if args.image is None and not args.monitor:
        parser.error("give an IMAGE, or --monitor")
    global DEBUG
    DEBUG = args.debug

    link = SerialLink(args.port, args.baud)
    try:
        if args.image is not None:
            send(link, args.image, args.baud, wait=args.wait)
        if args.monitor:
            monitor(link)
    finally:
        link.close()


if __name__ == "__main__":
    main()
