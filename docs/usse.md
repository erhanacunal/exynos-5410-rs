# The USSE assembler and its differential tester

The SGX544's shader instruction set (USSE2, the Series 5XT's) is undocumented. Its encodings
come from the stock driver's own assembler: `libusc.so` (in `E:\repo\galaxy_s4\vendor\lib`)
holds `useasm`'s back end, `UseAssembleInstruction`, an encoder from a `USE_INST` structure to
machine words. It has no disassembler, its error messages are compiled out, and its flag bits
are preprocessor definitions missing from the DWARF. Everything below was found by running it
under Unicorn and changing one thing at a time, and is checked against it continuously.

## The pieces

| Where | What |
|---|---|
| `exynos_5410_usse/` | The assembler: instructions (`Inst`, `Op`, `Operand`), `encode` to two words, text `parse` and printing, `assemble` of a whole program; `useasm::lower` gives the `USE_INST` libusc takes. `no_std`, no allocator: it runs on the phone too (`drivers::usse` re-exports it). |
| `exynos_5410_usse/tests/` | Host tests: `libusc_vectors.txt` (2311 random instructions both assemblers agreed on, as `text ; words`) and the words the first GPU programs were written with. No blob or Python needed. |
| `tools/blob_emu.py` | Loads a stock ARM blob at 0x10000 (Ghidra's base), applies its relocations, stubs its imports, calls its functions. |
| `tools/libusc.py` | The oracle: `UseAssembleInstruction` for the SGX544 revision 0x73 core description, as a library or a line server (`--serve`). A rejection names the check's address. |
| `tools/usse_probe.py` | Finds where fields go: changes each flag bit, register number bit, type, argument flag and index of an instruction in turn and prints the bits of the words that change (`--map` compact). |
| `tools/usse_ops.py` | `USEASM_OP_*`, from the DWARF. |
| `tools/usse/` | Host tool (its own workspace): `usse asm FILE [--rust NAME]`; `usse check FILE`, each line of a program through libusc too; and `usse diff`, the differential tester. |

    cargo test -p exynos_5410_usse --target host-tuple
    cd tools/usse; cargo run --release -- diff --count 20000 --seed 7
    cd tools/usse; cargo run --release -- asm program.usse --rust PROGRAM
    cd tools/usse; cargo run --release -- check program.usse
    python -I tools/usse_probe.py vmul --f1 601 8:0 0:0 688:f 0:0 688:f --map

## The differential tester

`usse diff` draws random instructions over every supported opcode, two in three from what our
encoder accepts (redrawn until it does) and the rest from anywhere: odd and out-of-range
register numbers, every bank, swizzles over all 4096, all predicates, modifiers, repeats. Each
goes through `encode` and, lowered to a `USE_INST`, through libusc; each also prints and must
parse back to itself. Outcomes per opcode:

- **same**: both accept, the same words;
- **DIFFER**: both accept, different words (a wrong field);
- **TOO-LAX**: ours accepts what libusc rejects (a missing check);
- **gap**: libusc accepts what ours rejects (not covered: where to extend next);
- **both-x**: both reject.

It fails on any DIFFER, TOO-LAX or text mismatch. State when written: 33 instructions, 100 000
random ones over two seeds (and 30 000 more of the samples alone), none of those; gaps only
where noted below.

## Syntax

    [pred] op[.mod...] operand, ...        ; comment (or //)

    phas #0, #0
    limm.skipinv r0, #1.5
    !p0 vmad.skipinv r8.xy, pa0, -r0.xxxx, |r4|
    smp2d.f32 r12, pa2, sa0, drc0
    smp2dbias.f32 r12, pa2.f16, sa0, r4, drc0
    vpcku8f32.skipinv.scale o0, r8, r10, xyzw
    wdf drc0
    mov.skipinv.end o0, pa0

Banks `r` temporaries, `o` outputs, `pa` primary and `sa` secondary attributes, `c` constants,
`drc` data-return counters, `#` immediates (decimal, `0x`, or float: `#1.5`). Source modifiers
`-` and `|...|`. A sample's coordinates take a format suffix, `.f16` or `.c10` (F32 without).
A destination's suffix is its write mask, a vector source's its swizzle (four
of `xyzw012h`, `h` = ½), a complex instruction's source its component. Predicates `p0`..`p3`,
`pn`, `!p0`, `!p1`, `!p2`. Modifiers `.skipinv .end .nosched .f2 .scale .f32 .f16 .data .info
.minpack .freep .rpt`*n*.

## What libusc's `USE_INST` takes

`USE_INST` (256 bytes): opcode, flags 1–3, test, 11 arguments of (number, type, flags, index,
named-register link). Flag bits found by probing:

- flags 1: bit 0 skip-invalid, 2 unknown (`.f2`), 3 no-schedule, 4–8 repeat count, 9–12
  write mask, 13–16 predicate (`USEASM_PRED_*`), 17 the end of the program (`.end`). Bit 1 is
  rejected everywhere on this core; bit 25 is dual issue (it follows `psNext`). Bits 2 and 17
  were first named the other way round; the GPU settled it (docs/gpu-render.md): a pixel
  program ending with bit 17's encoding ends, as `libGLESv2`'s own programs and its clear's
  `emitvertex` do, and one with bit 2's never does.
- flags 2: bit 8 scale (`vpck`).
- flags 3 (`USEASM_OPFLAGS3_*`, in the DWARF): `SAMPLEDATA`, `SAMPLEINFO`, `MINPACK`, `FREEP`.
- argument flags: bit 0 negate, 1 absolute value, 5–6 the component (`vrcp` and the like),
  22 and 24 the data format: F16 and C10 by their position (the names are inferred; on a
  sample's coordinates they set w1[3] and w1[4], the other formats' fields are not covered).
- flags 3 `SAMPLEDATAANDINFO` (0x8000) is `.data` and `.info` together (`SAMPLEDATA` with
  `SAMPLEINFO` is rejected).
- argument types (`USEASM_REGTYPE_*`): a vector source is followed by a swizzle argument (type
  0xf, three bits a lane); a sample ends with its DRC (0xa) and an internal source select
  (0x10: 0x15 none, 0x4e F32, 0x4f F16).

Quirks: a repeat count over 16 is taken and wrapped (17 encodes as 1); with no repeat, a sample
must have write mask 1 (`NoRepeatMaskOnSMPInstructions`).

## Encodings

Two words, w0 and w1; the opcode is w1[31:27]. Common w1 bits: 23 skip-invalid, 20 end.

**Register fields.** A register number field is 7 bits, or 6 bits holding a pair (64-bit)
register's number halved (the vector instructions'); the last four values of a field are not
temporaries (libusc rejects r124 up, and in a pair field r120 up). Constants are c0..c63.
Destination bank: w1[1:0] (temp 0, output 1, primary 2) and w1[19] extended (secondary).
Source slot 1: w0[31:30] bank (temp, output, primary, secondary), w1[17] extended (constant
bank 1 + ext, immediate bank 2 + ext). Source slot 2: the same at w0[29:28] and w1[16].
Constants and immediates keep their number unhalved even in pair fields.

**Predicates**, three encodings: long (p0 1, p1 2, p2 3, p3 4, !p0 5, !p1 6, pn 7) at w1[26:24]
(`mov`, complex, `smp`, `vpck`) or w1[11:9] (`limm`); vector order (p0 1, p1 2, p2 3, !p0 4,
!p1 5, !p2 6, pn 7) for the two-source vector instructions; two bits for `vmad` (p0 1, !p0 2,
pn 3).

- **`mov`** (01010): w0 = 0x20000000, dest w0[27:21], src slot 1 at w0[13:7]; w1 = 0x50010008,
  no-schedule w1[22], end w1[18], `.f2` w1[20], repeat − 1 at w1[15:12].
- **`limm`** (11111): w0 = v[20:0] | dest << 21; w1 = 0xfc200000 | v[31:30] << 16 | v[29:26]
  << 12 | v[25:21] << 4 | pred << 9, no-schedule w1[22], end w1[18].
- **`vmad`** (00000): dest pair w0[27:22]; a (temp or primary w1[2]) w0[17:12]; b slot 1
  w0[11:6]; c slot 2 w0[5:0]. Swizzles from tables of eight each: a's code (w0[19:18], w1[21]),
  b's (w0[21:20], w1[12]), c's w1[15:13]:
  - a: `xxxx yyyy zzzz wwww xyzw yzxw xyww zwxy`
  - b: `xxxx yyyy zzzz wwww xyzw xyyz yyww wyzw`
  - c: `xxxx yyyy zzzz wwww xyzw xzww xxyz xyzz`

  The product's sign w1[5] (−a or −b; both cancel), |a| w1[18], |b| w1[6], −c w1[3], |c| w1[4],
  mask w1[8:7], no-schedule w1[11].
- **Two-source vector** (00001): op at w0[14:12]: `vmul` 0, `vadd` 1, `vfrc` 2, `vdsx` 3, `vdsy`
  4, `vmin` 5, `vmax` 6, `vdp` 7 (`vsub` is rejected on this core). Dest pair w0[27:22], a slot 1
  w0[11:6], b slot 2 w0[5:0] (no immediate). a takes any swizzle, a lane at a time: x
  w0[17:15], y w0[20:18], z w0[21] and w1[3:2], w w1[18], w1[21], w1[22]. b from a table of
  sixteen at w1[15:12]: `xxxx yyyy zzzz wwww xyzw yzww xyzz xxyz xyxy xywz zxyw zwzw yzxz xxyy
  xzww xyz1`. −a w1[5] (`vmul` also −b, the product's sign), |a| w1[6], |b| w1[4].
- **Complex** (00110): `vrcp`, `vrsq`, `vlog`, `vexp` at w1[10:9]; dest w0[27:21] and src slot 1
  w0[13:7] (7-bit pair fields); the component w1[4:3]; mask (x 1, y 2) w0[1:0]; −s w1[5], |s|
  w1[6]; repeat − 1 w1[15:12].
- **`vpcku8f32`** (01000): dest w0[27:21] (not a pair), a slot 1 w0[13:8], b slot 2 w0[6:1], the
  byte mask w1[5:2], source format F32 6 << 9, scale w0[18]. Four select slots: 0 (w0[0],
  w0[7]), 1 w0[17:16], 2 w0[15:14], 3 w0[20:19]. Scaled, each written byte's select is in its
  own slot. Not scaled, the written bytes' selects are in consecutive slots, three bytes are
  rejected, and with four the third and fourth must repeat the first two (`abab`).
- **`vpckf32u8`** d, s, swizzle (libusc's VPCKF32U8, 345, three arguments): the pack's encoding
  with the formats the other way (destination F32 6 << 6, source U8 0 at w1[11:9]). Two floats
  an instruction: mask x, y or both (w1[5:2] as 1..3), into d and d + 1. One source, any
  register: its number halved in slot 1's pair field w0[13:8], the low bit at w0[7]; slot 2 is
  the immediate 0 (bank bits as for an immediate, w1[16] set), its number field w0[6:1] lane 0's
  select's high bit. Unscaled, only the mask x is accepted.
- **Samples** (11100): `smp1d/2d/3d` and their `bias`, `replace` and `grad` forms (libusc's
  `SMP*D`, `SMP*DBIAS`, `SMP*DREPLACE`, `SMP*DGRAD`, opcodes 111–122): `smp2dbias d, coord,
  state, lod, drc`. Dest w0[27:21] (temp, or primary w1[7]); coord pair w0[20:14] with its bank
  w1[2] (primary), w1[18] (output), both (secondary), its format w1[4:3] (F32 0, F16 1, C10 2);
  state slot 1 pair w0[13:7]; the level-of-detail operand (bias, level, or the gradients) slot 2
  pair w0[6:0], and without one (the plain forms) slot 2 holds the immediate 0 (w0[29], w1[16]);
  DRC w1[0]; dimensions − 1 w1[11:10]; mode w1[9:8] (none 0, bias 1, replace 2, gradient 3);
  result format w1[15:14] (none 0, F16 2, F32 3); data w1[5], info w1[6], minpack w1[19];
  repeat n: w1[21] | (n − 1) << 12, up to 4; no-schedule w1[22].
- **`phas`** (11111 0x7a): two immediates in slots 1 (w0[13:7]) and 2 (w0[6:0]); w1 =
  0xfa430000, no-schedule w1[11], end w1[19].
- **`wdf drc`** (11111 0x79): waits for a sample's data; w0 = 0, w1 = 0xf9200000 | drc,
  no-schedule w1[11].
- **`emitstate`, `emitvertex`**: w0 = 0xa0000000, the first immediate (two bits) w1[1:0], the
  second w0[13:7] (state) or w0[6:0] (vertex); w1 = 0xfb234000 | vertex << 12; no-schedule
  w1[11], end w1[18], free-partition w0[21].

## Known gaps

- `libGLESv2`'s hand-written code sets bits libusc's assembler never does (its clear program's
  `mov o0, pa0` is 0x50a50009 where libusc's `mov.skipinv.end` gives 0x50850009, bit 21):
  those words cannot be written in this syntax and are kept as data.
- Not covered yet: dual issue, the instruction test (`SETP`, `.test`), branches and labels,
  integer and bitwise instructions, the other packs and unpacks, data formats other than F32
  (but a sample's coordinates), index registers, globals and internal
  registers. libusc also lets a sample write r124–r127, which `encode` refuses.

## Adding an instruction

1. Find its opcode and arguments: `python -I tools/libusc.py --info N` gives the argument count;
   try types until it accepts (a rejection's address leads to the check in Ghidra or objdump).
2. Map it: `tools/usse_probe.py ... --map` and `--what flags,argflags,index`; for swizzles,
   enumerate all 4096 through `libusc.Usc().assemble`.
3. Add it to `Op` (name, roles, default mask, `useasm`), `encode` and the generator if it needs
   special operands, then `usse diff --op name` until DIFFER and TOO-LAX are zero.
4. Regenerate `exynos_5410_usse/tests/libusc_vectors.txt` (`diff --vectors`).
