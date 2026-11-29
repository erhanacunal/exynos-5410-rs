#!/usr/bin/env python3
"""Prints C structures from an ELF file's DWARF, pahole style: each member's offset, size,
type, and (with --deep) the members of nested structures, flattened to absolute offsets.

    python -I tools/dwarf_structs.py <lib.so> NAME [NAME...] [--deep] [--enum NAME]
    python -I tools/dwarf_structs.py <lib.so> --list PATTERN

NAME is a typedef or a struct tag. Used on the stock PowerVR blobs (which carry full DWARF)
to read the microkernel interface's structures (SGXMKIF_*), not committed anywhere.
"""

import re
import sys

from elftools.elf.elffile import ELFFile


def attr(die, name, default=None):
    a = die.attributes.get(name)
    return a.value if a is not None else default


def name_of(die):
    n = attr(die, "DW_AT_name")
    return n.decode() if isinstance(n, bytes) else n


class Dwarf:
    def __init__(self, path):
        self.file = open(path, "rb")
        self.elf = ELFFile(self.file)
        self.info = self.elf.get_dwarf_info()
        self.by_name = {}
        self.enums = {}
        for cu in self.info.iter_CUs():
            for die in cu.iter_DIEs():
                if die.tag in ("DW_TAG_structure_type", "DW_TAG_union_type", "DW_TAG_typedef"):
                    n = name_of(die)
                    if n and not attr(die, "DW_AT_declaration"):
                        self.by_name.setdefault(n, die)
                elif die.tag == "DW_TAG_enumeration_type":
                    n = name_of(die)
                    if n:
                        self.enums.setdefault(n, die)
                    for child in die.iter_children():
                        if child.tag == "DW_TAG_enumerator":
                            self.enums.setdefault(name_of(child), child)

    def ref(self, die, name="DW_AT_type"):
        a = die.attributes.get(name)
        if a is None:
            return None
        return die.get_DIE_from_attribute(name)

    def strip(self, t):
        while t is not None and t.tag in ("DW_TAG_typedef", "DW_TAG_volatile_type", "DW_TAG_const_type"):
            nt = self.ref(t)
            if nt is None:
                return t
            t = nt
        return t

    def size(self, t):
        if t is None:
            return 0
        s = attr(t, "DW_AT_byte_size")
        if s is not None:
            return s
        if t.tag in ("DW_TAG_typedef", "DW_TAG_volatile_type", "DW_TAG_const_type"):
            return self.size(self.ref(t))
        if t.tag == "DW_TAG_array_type":
            n = 1
            for sub in t.iter_children():
                if sub.tag == "DW_TAG_subrange_type":
                    up = attr(sub, "DW_AT_upper_bound")
                    cnt = attr(sub, "DW_AT_count")
                    n *= cnt if cnt is not None else (up + 1 if up is not None else 0)
            return n * self.size(self.ref(t))
        if t.tag == "DW_TAG_pointer_type":
            return 4
        return 0

    def type_name(self, t):
        if t is None:
            return "void"
        if t.tag == "DW_TAG_pointer_type":
            return self.type_name(self.ref(t)) + " *"
        if t.tag in ("DW_TAG_volatile_type", "DW_TAG_const_type"):
            return ("volatile " if t.tag == "DW_TAG_volatile_type" else "const ") + self.type_name(self.ref(t))
        if t.tag == "DW_TAG_array_type":
            dims = ""
            for sub in t.iter_children():
                if sub.tag == "DW_TAG_subrange_type":
                    up = attr(sub, "DW_AT_upper_bound")
                    cnt = attr(sub, "DW_AT_count")
                    dims += "[%s]" % (cnt if cnt is not None else (up + 1 if up is not None else ""))
            return self.type_name(self.ref(t)) + dims
        n = name_of(t)
        if n:
            return n
        if t.tag == "DW_TAG_structure_type":
            return "struct {...}"
        if t.tag == "DW_TAG_union_type":
            return "union {...}"
        if t.tag == "DW_TAG_subroutine_type":
            return "fn"
        return t.tag

    def members(self, t):
        t = self.strip(t)
        if t is None or t.tag not in ("DW_TAG_structure_type", "DW_TAG_union_type"):
            return []
        out = []
        for m in t.iter_children():
            if m.tag != "DW_TAG_member":
                continue
            loc = attr(m, "DW_AT_data_member_location", 0)
            if isinstance(loc, list):  # an expression: DW_OP_plus_uconst n
                loc = loc[1] if len(loc) > 1 else 0
            out.append((loc, name_of(m) or "", self.ref(m), attr(m, "DW_AT_bit_size"), attr(m, "DW_AT_bit_offset")))
        return out

    def dump(self, t, base, indent, deep, prefix):
        for off, name, mt, bits, bitoff in self.members(t):
            size = self.size(mt)
            bit = "" if bits is None else " :%d@%d" % (bits, bitoff or 0)
            full = prefix + name
            print("%s0x%04x %5d  %-40s %s%s" % ("  " * indent, base + off, size, full, self.type_name(mt), bit))
            inner = self.strip(mt)
            if deep and inner is not None:
                if inner.tag in ("DW_TAG_structure_type", "DW_TAG_union_type"):
                    self.dump(inner, base + off, indent + 1, deep, full + ".")
                elif inner.tag == "DW_TAG_array_type":
                    elem = self.ref(inner)
                    es = self.strip(elem)
                    if es is not None and es.tag in ("DW_TAG_structure_type", "DW_TAG_union_type"):
                        self.dump(es, base + off, indent + 1, deep, full + "[0].")

    def show(self, name, deep):
        die = self.by_name.get(name)
        if die is None:
            print("%s: not found" % name)
            return
        t = self.strip(die)
        print("%s  (%d bytes)" % (name, self.size(t)))
        self.dump(t, 0, 1, deep, "")
        print()

    def show_enum(self, name):
        die = self.enums.get(name)
        if die is None:
            print("%s: not found" % name)
            return
        if die.tag == "DW_TAG_enumerator":
            print("%s = %d" % (name, attr(die, "DW_AT_const_value")))
            return
        print("enum %s" % name)
        for c in die.iter_children():
            if c.tag == "DW_TAG_enumerator":
                print("  %-50s %d" % (name_of(c), attr(c, "DW_AT_const_value")))
        print()


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    d = Dwarf(argv[1])
    args = argv[2:]
    deep = "--deep" in args
    args = [a for a in args if a != "--deep"]
    i = 0
    while i < len(args):
        a = args[i]
        if a == "--list":
            pat = re.compile(args[i + 1])
            for n in sorted(set(d.by_name) | set(k for k, v in d.enums.items() if v.tag != "DW_TAG_enumerator")):
                if pat.search(n):
                    print(n)
            i += 2
        elif a == "--enum":
            d.show_enum(args[i + 1])
            i += 2
        else:
            d.show(a, deep)
            i += 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
