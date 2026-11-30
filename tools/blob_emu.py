#!/usr/bin/env python3
"""Runs functions of the stock PowerVR userspace blobs (ARM ELF shared objects) under Unicorn.

A library is loaded at 0x10000 (Ghidra's image base for these blobs, so addresses match),
its relocations applied; imports it calls land on stubs (`memset`, `memcpy` and a few others
are done here, the rest only reported). Its functions are found by name in the symbol tables
or, for static ones, in the DWARF. Used by `tools/libusc.py` (the reference USSE assembler)
and for program generators in `libGLESv2` (docs/gpu-render.md).

    lib = Lib("E:/repo/galaxy_s4/vendor/lib/libusc.so")
    lib.call("OpcodeArgumentCount", 0x116)

Needs `unicorn` and `pyelftools`.
"""

import struct
import sys

from elftools.elf.elffile import ELFFile
from elftools.elf.relocation import RelocationSection
from unicorn import UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_ARM, Uc
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_SP,
)

BASE = 0x10000
HEAP = 0x1000000
HEAP_SIZE = 0x400000
STACK = 0x1800000
STUB = 0x2000000  # undefined imports, then callbacks
CALLBACKS = STUB + 0x8000
RET = 0x20F0000
BX_LR = 0xE12FFF1E
ARGS = (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)


class Lib:
    def __init__(self, path, quiet=False):
        self.f = open(path, "rb")
        self.elf = ELFFile(self.f)
        self.quiet = quiet
        self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
        loads = [s for s in self.elf.iter_segments() if s["p_type"] == "PT_LOAD"]
        end = max(s["p_vaddr"] + s["p_memsz"] for s in loads)
        uc.mem_map(BASE, (end + 0xFFFF) & ~0xFFFF)
        for seg in loads:
            uc.mem_write(BASE + seg["p_vaddr"], seg.data())
        uc.mem_map(HEAP, HEAP_SIZE)
        uc.mem_map(STACK - 0x100000, 0x100000)
        uc.mem_map(STUB, 0x100000)
        uc.mem_write(RET, struct.pack("<I", BX_LR))

        self.syms = {}
        self.objects = {}
        for name in (".symtab", ".dynsym"):
            tab = self.elf.get_section_by_name(name)
            if tab is None:
                continue
            for s in tab.iter_symbols():
                if not s["st_value"]:
                    continue
                if s["st_info"]["type"] == "STT_FUNC":
                    self.syms.setdefault(s.name, BASE + s["st_value"])
                elif s["st_info"]["type"] == "STT_OBJECT":
                    self.objects.setdefault(s.name, BASE + s["st_value"])
        self._dwarf_done = False

        self.stubs = {}
        for sec in self.elf.iter_sections():
            if not isinstance(sec, RelocationSection):
                continue
            symtab = self.elf.get_section(sec["sh_link"])
            for r in sec.iter_relocations():
                kind = r["r_info_type"]
                off = BASE + r["r_offset"]
                (cur,) = struct.unpack("<I", uc.mem_read(off, 4))
                if kind == 23:  # R_ARM_RELATIVE
                    uc.mem_write(off, struct.pack("<I", cur + BASE))
                elif kind in (2, 21, 22):  # ABS32, GLOB_DAT, JUMP_SLOT
                    sym = symtab.get_symbol(r["r_info_sym"])
                    v = BASE + sym["st_value"] if sym["st_value"] else self._stub(sym.name)
                    uc.mem_write(off, struct.pack("<I", v + (cur if kind == 2 else 0)))
        self.callbacks = {}
        uc.hook_add(UC_HOOK_CODE, self._hook, begin=STUB, end=STUB + 0x10000)
        self.heap = HEAP

    def _stub(self, name):
        if name not in self.stubs:
            a = STUB + 8 * len(self.stubs)
            self.stubs[name] = a
            self.uc.mem_write(a, struct.pack("<II", BX_LR, 0))
        return self.stubs[name]

    def callback(self, fn):
        """An address the library can call: `fn(lib, r0, r1, r2, r3)` runs, its result in r0."""
        a = CALLBACKS + 8 * len(self.callbacks)
        self.uc.mem_write(a, struct.pack("<II", BX_LR, 0))
        self.callbacks[a] = fn
        return a

    def _hook(self, uc, addr, size, _):
        r = [uc.reg_read(x) for x in ARGS]
        if addr in self.callbacks:
            v = self.callbacks[addr](self, *r)
            if v is not None:
                uc.reg_write(UC_ARM_REG_R0, v & 0xFFFFFFFF)
            return
        name = next((k for k, v in self.stubs.items() if v == addr), None)
        if name == "memset":
            uc.mem_write(r[0], bytes([r[1] & 0xFF]) * r[2])
        elif name in ("memcpy", "memmove"):
            uc.mem_write(r[0], bytes(uc.mem_read(r[1], r[2])))
        elif name in ("__aeabi_uidiv", "__aeabi_uidivmod") and r[1]:
            uc.reg_write(UC_ARM_REG_R0, r[0] // r[1])
            uc.reg_write(UC_ARM_REG_R1, r[0] % r[1])
        elif name in ("__aeabi_idiv", "__aeabi_idivmod") and r[1]:
            a, b = (x - (1 << 32) if x >> 31 else x for x in (r[0], r[1]))
            q = abs(a) // abs(b) * (1 if (a < 0) == (b < 0) else -1)
            uc.reg_write(UC_ARM_REG_R0, q & 0xFFFFFFFF)
            uc.reg_write(UC_ARM_REG_R1, (a - q * b) & 0xFFFFFFFF)
        elif not self.quiet:
            print("  [import called: %s]" % name, file=sys.stderr)

    def _dwarf_functions(self):
        self._dwarf_done = True
        for cu in self.elf.get_dwarf_info().iter_CUs():
            for die in cu.iter_DIEs():
                at = die.attributes
                if die.tag == "DW_TAG_subprogram" and "DW_AT_low_pc" in at and "DW_AT_name" in at:
                    self.syms.setdefault(at["DW_AT_name"].value.decode(), BASE + at["DW_AT_low_pc"].value)

    def addr(self, fn):
        if fn not in self.syms and not self._dwarf_done:
            self._dwarf_functions()
        return self.syms[fn]

    def alloc(self, n, align=16):
        self.heap = (self.heap + align - 1) & ~(align - 1)
        a = self.heap
        self.heap += n
        if self.heap > HEAP + HEAP_SIZE:
            raise MemoryError("emulated heap exhausted")
        self.uc.mem_write(a, b"\0" * n)
        return a

    def mark(self):
        return self.heap

    def release(self, mark):
        self.heap = mark

    def write_words(self, a, words):
        self.uc.mem_write(a, struct.pack("<%dI" % len(words), *[w & 0xFFFFFFFF for w in words]))

    def words(self, a, n):
        return list(struct.unpack("<%dI" % n, self.uc.mem_read(a, 4 * n)))

    def cstr(self, a, limit=512):
        return bytes(self.uc.mem_read(a, limit)).partition(b"\0")[0].decode(errors="replace")

    def call(self, fn, *args):
        uc = self.uc
        addr = self.addr(fn) if isinstance(fn, str) else fn
        sp = STACK - 0x100
        extra = list(args[4:])
        sp -= 4 * len(extra)
        if extra:
            self.write_words(sp, extra)
        for r, v in zip(ARGS, args):
            uc.reg_write(r, v & 0xFFFFFFFF)
        uc.reg_write(UC_ARM_REG_SP, sp)
        uc.reg_write(UC_ARM_REG_LR, RET)
        uc.emu_start(addr, RET, count=2_000_000)
        if uc.reg_read(UC_ARM_REG_PC) != RET:
            raise RuntimeError("%s did not return (pc %#x)" % (fn, uc.reg_read(UC_ARM_REG_PC)))
        return uc.reg_read(UC_ARM_REG_R0)


def hexs(ws):
    return " ".join("%08x" % w for w in ws)
