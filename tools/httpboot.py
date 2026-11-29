#!/usr/bin/env python3
"""Sends an application image to `uart_boot` on the phone over WiFi, by HTTP: it runs it from RAM.

`uart_boot` built with WiFi (the chip's firmware and `network.txt` in `firmware/wifi/`, see
uart_boot/build.rs) joins the network 2 s after power-on, gets an address by DHCP and prints
it. The file is a `make bin` output, `<app>.bin`; a `boot.img` is taken too, its Android header
skipped. The image goes with its CRC-32 in `X-CRC32`, which the phone checks.

    httpboot.py --host 192.168.88.160 IMAGE      run it from RAM
    httpboot.py --wait 30 IMAGE                  retry for up to 30 s: start the script, then
                                                 power on or restart the phone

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


def send(host, data, wait_s):
    crc = zlib.crc32(data) & 0xFFFFFFFF
    connection = http.client.HTTPConnection(host, PORT, timeout=ANSWER_TIMEOUT_S)
    connection.sock = connect(host, wait_s)
    connection.sock.settimeout(ANSWER_TIMEOUT_S)
    log("httpboot: %d bytes, CRC %08x, to http://%s/boot" % (len(data), crc, host))
    begin = time.monotonic()
    connection.request("POST", "/boot", body=data, headers={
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
    parser.add_argument("image", help="a make bin output, <app>.bin, or a boot.img")
    parser.add_argument("--host", default=os.environ.get("EXYNOS_HOST") or "exynos5410",
                        help="the phone's address or name (default $EXYNOS_HOST, else exynos5410)")
    parser.add_argument("--wait", type=float, default=0.0, metavar="SECONDS",
                        help="retry connecting for this long, while the phone starts")
    args = parser.parse_args()
    sys.exit(0 if send(args.host, load(args.image), args.wait) else 1)


if __name__ == "__main__":
    main()
