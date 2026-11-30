#!/usr/bin/env python3
"""The reference USSE assembler: `libusc`'s `UseAssembleInstruction` (the stock driver's
`useasm` back end), run under Unicorn for the SGX544 revision 0x73 core description.

It takes one instruction as a `USE_INST` (opcode, three flag words, a test word and up to 11
arguments of number, type, flags and index; the layout and the enums are in libusc's DWARF)
and writes its machine words, or reports an error through the context's callback. This is
the oracle `usse_diff` checks our assembler against, and the probe used to find encodings.

    python -I tools/libusc.py --serve        line protocol on stdin/stdout (below)
    python -I tools/libusc.py --info OP      the opcode's argument count and descriptor flags

Protocol, one instruction a line, hexadecimal fields separated by spaces:

    request   OP FLAGS1 FLAGS2 FLAGS3 TEST NARGS (NUMBER TYPE FLAGS INDEX)*
    reply     ok COUNT WORD*          COUNT instructions of two words each
              err MESSAGE             the assembler rejected it (this build has no
                                      messages: MESSAGE names the check's address)

Needs `unicorn` and `pyelftools`, and the blob at $LIBUSC or
E:/repo/galaxy_s4/vendor/lib/libusc.so.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from blob_emu import Lib  # noqa: E402
from unicorn import UcError  # noqa: E402
from unicorn.arm_const import UC_ARM_REG_LR  # noqa: E402

LIBUSC = os.environ.get("LIBUSC", "E:/repo/galaxy_s4/vendor/lib/libusc.so")
SGX_CORE_ID_544 = 8
REVISION = 0x73
MAX_ARGS = 11
USE_INST_SIZE = 256
MAX_WORDS = 64


class Usc:
    def __init__(self, path=LIBUSC):
        self.lib = lib = Lib(path, quiet=True)
        table = lib.objects["g_sUseasmCoreTable"]
        self.core = None
        for i in range(64):
            core, rev = lib.words(table + 20 * i, 2)
            if core == SGX_CORE_ID_544 and rev == REVISION:
                self.core = table + 20 * i
                break
        if self.core is None:
            raise RuntimeError("no SGX544 revision 0x73 in g_sUseasmCoreTable")
        self.errors = []
        ctx = lib.alloc(32)
        for i in range(2, 8):
            lib.write_words(ctx + 4 * i, [lib.callback(lambda *_: 0)])
        lib.write_words(ctx + 0x18, [lib.callback(self._error)])
        self.ctx = ctx
        self.inst = lib.alloc(USE_INST_SIZE)
        self.out = lib.alloc(4 * MAX_WORDS)

    def _error(self, lib, ctx, inst, fmt, a3):
        # This build has its messages compiled out (the format is NULL): the call site
        # (an address in libusc, as Ghidra shows it) tells the checks apart.
        site = lib.uc.reg_read(UC_ARM_REG_LR) - 4
        msg = lib.cstr(fmt) if fmt else "rejected at %#x" % site
        self.errors.append(msg.strip())
        return 0

    def assemble(self, op, args, flags1=0, flags2=0, flags3=0, test=0):
        """Returns (words, errors): the words written (two an instruction) and the messages."""
        lib = self.lib
        if len(args) > MAX_ARGS:
            raise ValueError("at most %d arguments" % MAX_ARGS)
        words = [op, flags1, flags2, flags3, test]
        for a in args:
            n, t, f, i = (list(a) + [0, 0, 0, 0])[:4]
            words += [n, t, f, i, 0]
        words += [0] * (USE_INST_SIZE // 4 - len(words))
        lib.write_words(self.inst, words)
        lib.write_words(self.out, [0xDEADBEEF] * MAX_WORDS)
        self.errors = []
        try:
            n = lib.call("UseAssembleInstruction", self.core, self.inst, self.out, self.out, 0, self.ctx)
        except UcError as e:  # e.g. a dual-issue flag, which follows psNext (left NULL)
            return [], ["emulator fault: %s" % e]
        if n > MAX_WORDS:
            raise RuntimeError("assembler wrote %d words" % n)
        return lib.words(self.out, n), self.errors

    def arg_count(self, op):
        return self.lib.call("OpcodeArgumentCount", op)

    def desc_flags(self, op):
        return self.lib.call("OpcodeDescFlags", op)


def serve(usc):
    for line in sys.stdin:
        f = line.split()
        if not f:
            continue
        try:
            v = [int(x, 16) for x in f]
            op, f1, f2, f3, test, nargs = v[:6]
            args = [v[6 + 4 * k : 10 + 4 * k] for k in range(nargs)]
            words, errors = usc.assemble(op, args, f1, f2, f3, test)
            if errors:
                reply = "err " + errors[0].replace("\n", " ")
            else:
                reply = "ok %x %s" % (len(words) // 2, " ".join("%x" % w for w in words))
        except Exception as e:  # noqa: BLE001 — the reply carries it
            reply = "err oracle: %s" % e
        sys.stdout.write(reply + "\n")
        sys.stdout.flush()


def main(argv):
    usc = Usc()
    if argv[1:2] == ["--serve"]:
        serve(usc)
    elif argv[1:2] == ["--info"]:
        op = int(argv[2], 0)
        print("op %d: %d arguments, descriptor flags %#x" % (op, usc.arg_count(op), usc.desc_flags(op)))
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
