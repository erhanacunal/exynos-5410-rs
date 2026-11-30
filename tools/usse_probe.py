#!/usr/bin/env python3
"""Finds where an instruction's fields go: takes one instruction (a `USE_INST` template for
`libusc`'s assembler, `tools/libusc.py`), changes one thing at a time and prints the bits of
the two words that change, or the check that rejects it.

    python -I tools/usse_probe.py OP [--f1 X] [--f2 X] [--f3 X] [--test X] ARG... [--what W]

An ARG is NUMBER:TYPE[:FLAGS[:INDEX]], in hexadecimal (types: 0 temporary, 1 output, 2
primary attribute, 3 secondary attribute, 6 FP constant, 8 immediate, 0xc predicate, 0xf
swizzle, 0x10 internal source select; the rest in libusc's USEASM_REGTYPE). W is any of
`flags`, `numbers`, `types`, `argflags`, `index` (default: all of them). OP may be a name
from USEASM_OPCODE (`vmad`) or a number.

    python -I tools/usse_probe.py vmad --f1 601 8:0 0:2 688:f 0:0 688:f 4:0 688:f
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from libusc import Usc  # noqa: E402
from usse_ops import OPCODES  # noqa: E402


def show(words):
    return " ".join("%08x" % w for w in words)


def bits(diff):
    """The bits set in a two-word XOR as w0[n] / w1[n]."""
    return ",".join("w%d[%d]" % (k, b) for k, w in enumerate(diff) for b in range(31, -1, -1) if w >> b & 1)


def field_map(run, flags, args, base):
    """For each argument, where each bit of its number lands (- unchanged, ! rejected), and
    which register types it takes (with the bits that change)."""
    for i, arg in enumerate(args):
        cells = []
        for b in range(11):
            ar = [list(x) for x in args]
            ar[i][0] ^= 1 << b
            w, e = run(flags, ar)
            cells.append("%d:%s" % (b, "!" if e else bits([x ^ y for x, y in zip(w, base)]) or "-"))
        print("arg%d (%s) number  %s" % (i, ":".join("%x" % x for x in arg), " ".join(cells)))
        types = []
        for t in range(0x15):
            if t == arg[1]:
                continue
            ar = [list(x) for x in args]
            ar[i][1] = t
            w, e = run(flags, ar)
            if not e:
                types.append("%x=%s" % (t, bits([x ^ y for x, y in zip(w, base)]) or "same"))
        print("      types  %s" % " ".join(types))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("op")
    ap.add_argument("args", nargs="*")
    for f in ("f1", "f2", "f3", "test"):
        ap.add_argument("--" + f, default="0")
    ap.add_argument("--what", default="flags,numbers,types,argflags,index")
    ap.add_argument("--map", action="store_true", help="a compact map: each number bit's word bits")
    a = ap.parse_args()
    op = OPCODES[a.op.upper()] if a.op.upper() in OPCODES else int(a.op, 0)
    flags = [int(getattr(a, f), 16) for f in ("f1", "f2", "f3", "test")]
    args = [[int(x, 16) for x in s.split(":")] + [0] * (4 - len(s.split(":"))) for s in a.args]
    usc = Usc()

    def run(fl, ar):
        return usc.assemble(op, ar, *fl)

    base, err = run(flags, args)
    print("base: %s" % (err[0] if err else show(base)))
    if err:
        return 1

    def report(label, fl, ar):
        w, e = run(fl, ar)
        if e:
            print("  %-28s %s" % (label, e[0]))
        elif w != base:
            if len(w) == len(base):
                print("  %-28s %s  ^ %s" % (label, show(w), show([x ^ y for x, y in zip(w, base)])))
            else:
                print("  %-28s %s  (%d words)" % (label, show(w), len(w)))

    if a.map:
        return field_map(run, flags, args, base)
    what = a.what.split(",")
    if "flags" in what:
        for k, name in enumerate(("flags1", "flags2", "flags3", "test")):
            for b in range(32):
                fl = list(flags)
                if fl[k] >> b & 1:
                    continue
                fl[k] |= 1 << b
                report("%s |= %08x" % (name, 1 << b), fl, args)
    for i, arg in enumerate(args):
        if "numbers" in what:
            for b in range(12):
                ar = [list(x) for x in args]
                ar[i][0] ^= 1 << b
                report("arg%d number ^= %#x" % (i, 1 << b), flags, ar)
        if "types" in what:
            for t in list(range(0x15)):
                if t == arg[1]:
                    continue
                ar = [list(x) for x in args]
                ar[i][1] = t
                report("arg%d type = %#x" % (i, t), flags, ar)
        if "argflags" in what:
            for b in range(32):
                ar = [list(x) for x in args]
                if ar[i][2] >> b & 1:
                    continue
                ar[i][2] |= 1 << b
                report("arg%d flags |= %08x" % (i, 1 << b), flags, ar)
        if "index" in what:
            for v in (1, 2, 3):
                ar = [list(x) for x in args]
                ar[i][3] = v
                report("arg%d index = %d" % (i, v), flags, ar)
    return 0


if __name__ == "__main__":
    sys.exit(main())
