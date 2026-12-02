#!/usr/bin/env python3
"""Sends an application image to `uart_boot` on the phone over WiFi, by HTTP: it runs it from RAM.

`uart_boot` built with WiFi (the chip's firmware and `network.txt` in `firmware/wifi/`, see
uart_boot/build.rs) joins the network 2 s after power-on, gets an address by DHCP and prints
it. The file is a `make bin` output, `<app>.bin`; a `boot.img` is taken too, its Android header
skipped. The image goes with its CRC-32 in `X-CRC32`, which the phone checks.

    httpboot.py --host 192.168.88.160 IMAGE      run it from RAM
    httpboot.py --wait 30 IMAGE                  retry for up to 30 s: start the script, then
                                                 power on or restart the phone
    httpboot.py --save IMAGE                     save it as the application uart_boot boots
                                                 at power-on (ferrite/ferrite.bin), then run it
    httpboot.py --system FILE [--system FILE]    save files in system/ on USERDATA (its ext4)

`--system` takes the WiFi files under their names in `firmware/wifi/` and saves them as
uart_boot reads them: bcmdhd_sta.bin as wififw.bin, nvram_net.txt as wifinv.txt, network.txt
as wifi.txt; any other file under its own name, in lower case. NAME=FILE gives the name.

The host defaults to $EXYNOS_HOST, else `exynos5410`, the name uart_boot gives DHCP (many
routers resolve it, often as `exynos5410.lan` or `exynos5410.local`). Plain curl works too,
without the CRC:

    curl --data-binary @IMAGE http://192.168.88.160/boot
"""

import argparse
import http.client
import os
import socket
import struct
import sys
import time
import zlib

ANDROID_MAGIC = b"ANDROID!"
ZIMAGE_MAGIC_OFFSET = 0x24
ZIMAGE_MAGIC = 0x016F2818
PORT = 80
CONNECT_TIMEOUT_S = 2.0
ANSWER_TIMEOUT_S = 30.0
RETRY_S = 0.5


def log(text):
    sys.stderr.write(text + "\n")
    sys.stderr.flush()


def load(path):
    with open(path, "rb") as file:
        data = file.read()
    if data.startswith(ANDROID_MAGIC):
        # boot_img_hdr: kernel_size at 8, page_size at 36; the kernel starts one page in.
        kernel_size, = struct.unpack_from("<I", data, 8)
        page_size, = struct.unpack_from("<I", data, 36)
        data = data[page_size:page_size + kernel_size]
        log("httpboot: boot.img, kernel of %d bytes" % len(data))
    if len(data) < ZIMAGE_MAGIC_OFFSET + 4 or struct.unpack_from("<I", data, ZIMAGE_MAGIC_OFFSET)[0] != ZIMAGE_MAGIC:
        raise SystemExit("httpboot: %s is not an image of ours (no zImage magic)" % path)
    return data


def connect(host, wait_s):
    """A connection to the phone, retried until `wait_s` has passed."""
    deadline = time.monotonic() + wait_s
    tries = 0
    while True:
        tries += 1
        try:
            return socket.create_connection((host, PORT), timeout=CONNECT_TIMEOUT_S)
        except OSError as error:
            if time.monotonic() >= deadline:
                hint = "" if wait_s else " (is uart_boot waiting? --wait retries)"
                raise SystemExit("httpboot: %s:%d: %s%s" % (host, PORT, error, hint))
            if tries == 1:
                log("httpboot: waiting for %s:%d ..." % (host, PORT))
            time.sleep(RETRY_S)


SYSTEM_NAMES = {"bcmdhd_sta.bin": "wififw.bin", "nvram_net.txt": "wifinv.txt", "network.txt": "wifi.txt"}
NAME_CHARS = set("abcdefghijklmnopqrstuvwxyz0123456789.-_")


def system_file(argument):
    """(name in system/, bytes) for a --system argument: FILE or NAME=FILE."""
    if "=" in argument and not os.path.exists(argument):
        name, path = argument.split("=", 1)
    else:
        path = argument
        base = os.path.basename(path)
        name = SYSTEM_NAMES.get(base, base.lower())
    if not name or len(name) > 32 or name[0] == "." or set(name) - NAME_CHARS:
        raise SystemExit("httpboot: %r: a name of lower case letters, digits, . - _, at most 32" % name)
    with open(path, "rb") as file:
        return name, file.read()


def send(host, data, wait_s, path="/boot"):
    crc = zlib.crc32(data) & 0xFFFFFFFF
    connection = http.client.HTTPConnection(host, PORT, timeout=ANSWER_TIMEOUT_S)
    connection.sock = connect(host, wait_s)
    connection.sock.settimeout(ANSWER_TIMEOUT_S)
    log("httpboot: %d bytes, CRC %08x, to http://%s%s" % (len(data), crc, host, path))
    begin = time.monotonic()
    connection.request("POST", path, body=data, headers={
        "Content-Type": "application/octet-stream",
        "X-CRC32": "%08x" % crc,
    })
    response = connection.getresponse()
    answer = response.read().decode("utf-8", "replace").strip()
    seconds = max(time.monotonic() - begin, 1e-3)
    log("httpboot: %d %s in %.1f s (%.0f KiB/s): %s" % (
        response.status, response.reason, seconds, len(data) / 1024 / seconds, answer))
    return response.status == 200


def main():
    parser = argparse.ArgumentParser(description="Send an image to uart_boot over HTTP.")
    parser.add_argument("image", nargs="?", help="a make bin output, <app>.bin, or a boot.img")
    parser.add_argument("--system", action="append", default=[], metavar="[NAME=]FILE",
                        help="save FILE in system/ on USERDATA (repeatable), before IMAGE if both")
    parser.add_argument("--host", default=os.environ.get("EXYNOS_HOST") or "exynos5410",
                        help="the phone's address or name (default $EXYNOS_HOST, else exynos5410)")
    parser.add_argument("--wait", type=float, default=0.0, metavar="SECONDS",
                        help="retry connecting for this long, while the phone starts")
    parser.add_argument("--save", action="store_true",
                        help="POST /save: keep IMAGE as the application booted at power-on, then run it")
    args = parser.parse_args()
    if args.image is None and not args.system:
        parser.error("give an IMAGE, or --system FILE")
    ok = True
    for argument in args.system:
        name, data = system_file(argument)
        ok = send(args.host, data, args.wait, "/system/" + name) and ok
    if args.image is not None:
        path = "/save" if args.save else "/boot"
        ok = send(args.host, load(args.image), args.wait, path) and ok
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
