#!/usr/bin/env python3
"""Sends an application image to `uart_boot` on the phone over WiFi, by HTTP: it runs it from RAM.

`uart_boot` built with WiFi (the chip's firmware and `network.txt` in `firmware/wifi/`, see
uart_boot/build.rs) joins the network 2 s after power-on, gets an address by DHCP and prints
it. The file is a `make bin` output, `<app>.bin`; a `boot.img` is taken too, its Android header
skipped. The image goes with its CRC-32 in `X-CRC32`, which the phone checks.

    httpboot.py --host 192.168.88.160 IMAGE      run it from RAM
    httpboot.py --wait 30 IMAGE                  retry for up to 30 s: start the script, then
                                                 power on or restart the phone
    httpboot.py --system FILE [--system FILE]    save WiFi's files on USERDATA (its ext4):
                                                 /etc/wifi.txt, /usr/lib/firmware/wifi/
    httpboot.py --tree DIR                       pack DIR and unpack it onto USERDATA from its
                                                 root: DIR/bin/x becomes /bin/x
    httpboot.py --tree ROOT.tar.gz --at /usr     unpack an archive (tar, tar.gz) below /usr
    httpboot.py --put hello=/bin/hello           write one file (LOCAL=REMOTE), its
                                                 directories made
    httpboot.py --put app.bin=/sbin/init         make an image the one uart_boot boots at
                                                 power-on: init, looked for at /sbin/init,
                                                 /etc/init, /bin/init, /bin/sh; a script
                                                 (#!/path/of/an/image argument) does too
    httpboot.py --mkdir /tmp --delete /bin/old   make a directory; remove a file or an empty
                                                 directory
    httpboot.py --ls /bin                        list a directory
    httpboot.py --format                         format USERDATA as our ext4, ERASING all of
                                                 it; asks first, unless --yes

The files written with --tree, --put and --mkdir are those of the system that is started from
USERDATA. They are done in the order format, system, tree, mkdir, put, delete, ls, all before IMAGE, and
what follows a step that failed is not done: `--format --system ... --tree root/` makes
USERDATA anew and fills it in one go.

`--system` takes the WiFi files under their names in `firmware/wifi/` and saves them where
uart_boot reads them: bcmdhd_sta.bin as /usr/lib/firmware/wifi/wififw.bin, nvram_net.txt as
/usr/lib/firmware/wifi/wifinv.txt, network.txt as /etc/wifi.txt. NAME=FILE gives the name
(wififw.bin, wifinv.txt or wifi.txt) to a file called otherwise.

The host defaults to $EXYNOS_HOST, else `exynos5410`, the name uart_boot gives DHCP (many
routers resolve it, often as `exynos5410.lan` or `exynos5410.local`). Plain curl works too,
without the CRC:

    curl --data-binary @IMAGE http://192.168.88.160/boot
"""

import argparse
import gzip
import http.client
import io
import os
import socket
import struct
import sys
import tarfile
import time
import urllib.parse
import zlib

ANDROID_MAGIC = b"ANDROID!"
ZIMAGE_MAGIC_OFFSET = 0x24
ZIMAGE_MAGIC = 0x016F2818
PORT = 80
CONNECT_TIMEOUT_S = 2.0
ANSWER_TIMEOUT_S = 30.0
# Unpacking a tree writes every file to the card before the answer comes.
TREE_TIMEOUT_S = 600.0
# What POST /format must hold to be meant.
FORMAT_WORDS = b"erase USERDATA"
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


def system_file(argument):
    """(the name uart_boot knows it by, bytes) for a --system argument: FILE or NAME=FILE."""
    if "=" in argument and not os.path.exists(argument):
        name, path = argument.split("=", 1)
    else:
        path = argument
        base = os.path.basename(path)
        name = SYSTEM_NAMES.get(base, base.lower())
    if name not in SYSTEM_NAMES.values():
        raise SystemExit("httpboot: --system %r: one of %s (NAME=FILE names a file called otherwise)" % (
            name, ", ".join(sorted(set(SYSTEM_NAMES) | set(SYSTEM_NAMES.values())))))
    with open(path, "rb") as file:
        return name, file.read()


def send(host, data, wait_s, path="/boot", method="POST", timeout_s=ANSWER_TIMEOUT_S):
    crc = zlib.crc32(data) & 0xFFFFFFFF
    connection = http.client.HTTPConnection(host, PORT, timeout=timeout_s)
    connection.sock = connect(host, wait_s)
    connection.sock.settimeout(timeout_s)
    log("httpboot: %s http://%s%s, %d bytes, CRC %08x" % (method, host, path, len(data), crc))
    begin = time.monotonic()
    headers = {"X-CRC32": "%08x" % crc, "Content-Type": "application/octet-stream"} if data else {}
    connection.request(method, path, body=data, headers=headers)
    response = connection.getresponse()
    answer = response.read().decode("utf-8", "replace").strip()
    seconds = max(time.monotonic() - begin, 1e-3)
    if method == "GET":
        log("httpboot: %d %s" % (response.status, response.reason))
        print(answer)
    else:
        log("httpboot: %d %s in %.1f s (%.0f KiB/s): %s" % (
            response.status, response.reason, seconds, len(data) / 1024 / seconds, answer))
    return response.status == 200


def tree_archive(path):
    """The bytes to POST to /tree for PATH: an archive as it is, a directory packed."""
    if not os.path.isdir(path):
        with open(path, "rb") as file:
            return file.read()

    def plain(info):
        # Who packed it, and when, is nothing the phone keeps: the same tree gives the same bytes.
        info.uid = info.gid = 0
        info.uname = info.gname = ""
        info.mtime = 0
        return info

    packed = io.BytesIO()
    with tarfile.open(fileobj=packed, mode="w", format=tarfile.PAX_FORMAT) as archive:
        for name in sorted(os.listdir(path)):
            archive.add(os.path.join(path, name), arcname=name, filter=plain)
    # No time in the gzip header either.
    return gzip.compress(packed.getvalue(), mtime=0)


def remote(path):
    """PATH on the phone as a URL holds it."""
    if not path.startswith("/"):
        raise SystemExit("httpboot: %r: a path on the phone starts with /" % path)
    return urllib.parse.quote(path)


def put_file(argument):
    """(path on the phone, bytes) for a --put argument, LOCAL=REMOTE."""
    local, separator, path = argument.rpartition("=")
    if not separator or not local or path.endswith("/"):
        raise SystemExit("httpboot: --put %r: LOCAL=REMOTE, a file and its whole path on the phone" % argument)
    with open(local, "rb") as file:
        return remote(path), file.read()


def main():
    parser = argparse.ArgumentParser(description="Send an image to uart_boot over HTTP.")
    parser.add_argument("image", nargs="?", help="a make bin output, <app>.bin, or a boot.img")
    parser.add_argument("--system", action="append", default=[], metavar="[NAME=]FILE",
                        help="save a WiFi file on USERDATA, where uart_boot reads it (repeatable), before IMAGE if both")
    parser.add_argument("--tree", action="append", default=[], metavar="DIR|ARCHIVE",
                        help="unpack a directory, or a tar or tar.gz, onto USERDATA (repeatable)")
    parser.add_argument("--at", default="/", metavar="PATH",
                        help="where --tree unpacks: a directory on the phone (default /)")
    parser.add_argument("--mkdir", action="append", default=[], metavar="PATH",
                        help="make a directory on USERDATA, and the ones above it (repeatable)")
    parser.add_argument("--put", action="append", default=[], metavar="LOCAL=REMOTE",
                        help="write file LOCAL as REMOTE on USERDATA (repeatable)")
    parser.add_argument("--delete", action="append", default=[], metavar="PATH",
                        help="remove a file or an empty directory on USERDATA (repeatable)")
    parser.add_argument("--ls", action="append", default=[], metavar="PATH",
                        help="list a directory on USERDATA (repeatable)")
    parser.add_argument("--format", action="store_true",
                        help="format USERDATA as our ext4 first: ERASES everything on it, "
                             "init and the WiFi files too")
    parser.add_argument("--yes", action="store_true", help="do not ask before --format")
    parser.add_argument("--host", default=os.environ.get("EXYNOS_HOST") or "exynos5410",
                        help="the phone's address or name (default $EXYNOS_HOST, else exynos5410)")
    parser.add_argument("--wait", type=float, default=0.0, metavar="SECONDS",
                        help="retry connecting for this long, while the phone starts")
    args = parser.parse_args()
    files = args.tree or args.mkdir or args.put or args.delete or args.ls or args.format
    if args.image is None and not args.system and not files:
        parser.error("give an IMAGE, or one of --system, --tree, --put, --mkdir, --delete, --ls, --format")
    # Everything that is read from this side, before anything is erased on the other.
    system = [system_file(argument) for argument in args.system]
    trees = [tree_archive(argument) for argument in args.tree]
    puts = [put_file(argument) for argument in args.put]
    image = load(args.image) if args.image is not None else None
    if args.format:
        if not args.yes:
            log("httpboot: --format ERASES everything on USERDATA of %s: its files, init," % args.host)
            log("httpboot: the WiFi firmware and network (unless sent again).")
            try:
                answer = input("Type erase to go on: ")
            except EOFError:
                answer = ""
            if answer.strip() != "erase":
                raise SystemExit("httpboot: nothing erased")
        if not send(args.host, FORMAT_WORDS, args.wait, "/format", timeout_s=TREE_TIMEOUT_S):
            raise SystemExit("httpboot: not formatted: nothing else done")
    ok = True
    for name, data in system:
        ok = send(args.host, data, args.wait, "/system/" + name) and ok
    for data in trees:
        at = remote(args.at).strip("/")
        path = "/tree/" + at if at else "/tree"
        ok = send(args.host, data, args.wait, path, timeout_s=TREE_TIMEOUT_S) and ok
    for argument in args.mkdir:
        ok = send(args.host, b"", args.wait, "/fs" + remote(argument).rstrip("/") + "/", "PUT") and ok
    for path, data in puts:
        ok = send(args.host, data, args.wait, "/fs" + path, "PUT") and ok
    for argument in args.delete:
        ok = send(args.host, b"", args.wait, "/fs" + remote(argument), "DELETE") and ok
    for argument in args.ls:
        ok = send(args.host, b"", args.wait, "/fs" + remote(argument), "GET") and ok
    if args.image is not None:
        ok = send(args.host, image, args.wait) and ok
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
