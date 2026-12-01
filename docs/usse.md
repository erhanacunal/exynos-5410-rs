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
| `exynos_5410_usse/` | The assembler: instructions (`Inst`, `Op`, `Operand`), `encode` to two words, text `parse` and printing, `assemble` of a whole program; `decode` and `disassemble` back; `useasm::lower` gives the `USE_INST` libusc takes. `no_std`, no allocator: it runs on the phone too (`drivers::usse` re-exports it). |
| `exynos_5410_usse/tests/` | Host tests: `libusc_vectors.txt` (6564 random instructions both assemblers agreed on, as `text ; words`) and the words the first GPU programs were written with. No blob or Python needed. |
| `tools/blob_emu.py` | Loads a stock ARM blob at 0x10000 (Ghidra's base), applies its relocations, stubs its imports, calls its functions. |
| `tools/libusc.py` | The oracle: `UseAssembleInstruction` for the SGX544 revision 0x73 core description, as a library or a line server (`--serve`). A rejection names the check's address. |
| `tools/usse_probe.py` | Finds where fields go: changes each flag bit, register number bit, type, argument flag and index of an instruction in turn and prints the bits of the words that change (`--map` compact). |
| `tools/usse_ops.py` | `USEASM_OP_*`, from the DWARF. |
| `tools/usse/` | Host tool (its own workspace): `usse asm FILE [--rust NAME]`; `usse dis FILE [--words]`, hexadecimal words to a listing; `usse check FILE`, each line of a program through libusc too; and `usse diff`, the differential tester. |

    cargo test -p exynos_5410_usse --target host-tuple
    cd tools/usse; cargo run --release -- diff --count 20000 --seed 7
    cd tools/usse; cargo run --release -- asm program.usse --rust PROGRAM
    cd tools/usse; cargo run --release -- check program.usse
    cd tools/usse; cargo run --release -- dis words.hex --words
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
where noted below. With the vector tests (counted apart, `vadd.t`): 100 000 more over two
seeds and 40 000 of the eight testable instructions alone, none of those. With `br` and `ba`
(35 instructions): 100 000 more over two seeds, and 6000 of the branches alone, none. With
the seven bitwise instructions (42): 60 000 more, and 74 000 of them alone, none. With the
integer ones (50): 60 000 more, and 56 000 of the eight alone, none. With the dual-issue
pairs (the 20 operations of a pair, 122 with the packs): 14 000 random pairs, 8857 the same
as libusc's, the rest rejected by both; and 9000 over everything, none.

Each instruction ours accepts (or, where only libusc does, libusc's words) also goes through
the disassembler: its words must decode to an instruction that encodes to them again and
prints a text that parses back to it (**DIS** otherwise). 200 000 over five seeds, 140 561
accepted: none. A decoder bug planted on purpose (`vmad`'s |b| read from |c|'s bit) shows as
488 DIS in 3000.

A branch's target goes to libusc as a label: the oracle's context answers label 0's address
(`pfnGetLabelAddress`), and places a `br` at instruction 2^19 of the program (`puInst` −
`puBaseInst`) so that no target falls below 0, nor on 0xffffffff, which libusc takes for a
label not known yet.

## The disassembler

`decode` reads each family's fields back from where `encode` puts them, by the same tables
(the swizzles, the dual-issue slot maps and operation codes), and keeps the result only if
`encode` gives the very same words again: it never guesses. Words outside what the assembler
covers are an error, not a wrong text. Where several texts give the same words it picks the
plainest: no mask where it is the default, `mov` for `or d, a, #0`, `-a` for `vmad`'s and
`vmul`'s product sign (on `b` when `a` is an immediate), `iadd16`/`isub16`/`imul16` for the
`ima16` they are, `.rpt1` dropped (no repeat), x in the lanes a pack does not write, and in a
three-lane pair w after `xyz` (else the third lane again) as the unused fourth. A pair's
`.nosched` encodes nothing, so it never comes back. An immediate with a negate or absolute
value (which the text cannot write) is refused.

`disassemble(words, with_words, out)` writes a listing that `assemble` takes back: branch
targets inside the program as labels `l`*n* (the instruction's index, up to 64 of them), the
words as a comment with `with_words`, and a pair of words it cannot decode as `.words w0, w1`
(assembled back as they are). Checked by the corpus (each of its 6564 word pairs decodes,
encodes back, and prints a text that parses back; 3666 to their own text, the rest other
spellings of the same words) and a program with labels in the tests.

**Words by other hands.** `nearest(words)` is looser: the instruction of the words' family
whose encoding differs from them in the fewest bits, and those bits. The listing adds it to a
`.words` line that is at most 16 bits off: `; near mov.skipinv.rpt3 o0, pa0 (but for 00000000
00200000)`. It is a reading aid, not a decoding: the bits it names may matter. libGLESv2's
hand-written programs (`sgx_render`'s background vertex program is one) need it, as they set
bits libusc never does, in fields the instruction does not use:

- w1[21] on `mov` (and the packs): in `EncodeBitwiseInstruction` the bit that makes w1[15:12]
  a repeat count rather than a repeat mask, on cores with repeat masks; libusc, for this
  core, puts the count there without it. Measured (`gpu_render_test` probes 54–59): `mov.rpt3
  r0, r4` copies r4..r6 to r0..r2 either way.
- A one-source pack's second slot as `pa0` (libusc: the immediate 0), and the selects of the
  lanes it does not write: the same select in every slot.
- `emitstate`'s w1[19]: source 0's bank extension (`EncodeEmitInstruction`), which it has none
  of.

Those programs run as libGLESv2 wrote them on the GPU (the background vertex program), so
those bits are not what they do; only w1[21] is measured on its own.

## Syntax

    [pred] op[.mod...] operand, ...        ; comment (or //)

    phas #0, #0
    limm.skipinv r0, #1.5
    !p0 vmad.skipinv r8.xy, pa0, -r0.xxxx, |r4|
    smp2d.f32 r12, pa2, sa0, drc0
    smp2dbias.f32 r12, pa2.f16, sa0, r4, drc0
    vpcku8f32.skipinv.scale o0, r8, r10, xyzw
    vdp4.skipinv r4, i0, -i1 + frcp i2, r0.x   ; a dual-issue pair
    wdf drc0
    vadd.tlt _, p0, r2, -r4               ; p0 = r2 < r4
    p0 br done                            ; a label, or #n
    mov.skipinv o0, pa1
done:
    mov.skipinv.end o0, pa0

Banks `r` temporaries, `o` outputs, `pa` primary and `sa` secondary attributes, `c` constants,
`drc` data-return counters, `#` immediates (decimal, `0x`, or float: `#1.5`). Source modifiers
`-` and `|...|`, and `~` (the complement: a bitwise instruction's second source, `~r2`,
`~#0xffff`), and `.lo`/`.hi` (a 16-bit half: `imae`'s sources), and a byte format (`ima16`'s
b and c: `r2.u8.hi`, `#5.s8`). A sample's coordinates take a format suffix, `.f16` or `.c10` (F32 without).
A destination's suffix is its write mask, a vector source's its swizzle (four
of `xyzw012h`, `h` = ½), a complex instruction's source its component. Predicates `p0`..`p3`,
`pn`, `!p0`, `!p1`, `!p2`. Modifiers `.skipinv .end .nosched .f2 .scale .f32 .f16 .data .info
.minpack .freep .rpt`*n*.

A **test** (`vmul vadd vfrc vdsx vdsy vmin vmax vdp`): a condition `.tgt .tge .teq .tlt .tle
.tne` on the result, and a channel select `.c1 .c2 .c3 .andall .orall .perchan` (channel 0
without one). Its operands are the destination (`_`: not written back), the predicate written
(`p0`..`p3`), then the two sources: `vadd.tge r0, p1, r2, r4`. The destination's mask is x.

A **dual-issue pair**: two operations on one line, `first + second`, one instruction. The
operations: `vmad3 vdp3 vmul3 vadd3 vssq3 vmov3` and their four-lane forms, and `frsq frcp
fmad fadd fmul fsubflr fexp flog` (one float: a component on each source). Their registers
are the internal ones, `i0`..`i2`, but for one destination and one source from the unified
store (`r o pa`, and `sa` for the source). The second takes no modifiers or predicate: the
first's (`.skipinv .nosched .f16`, a short predicate) are the pair's. A destination without
a mask gets the one the pair must have. The assembler picks the mode (three lanes or four)
and the source configuration (which slots the sources take) from the operands.

**Raw words**: `.words w0, w1` in a program is an instruction given as its two words
(decimal or `0x`), for encodings this syntax has no text for; `parse` of a single line
refuses it.

**Labels and branches**: `name:` before an instruction or alone on a line names the address
of the next instruction (in instructions from the program's start); `br name` branches
relative to itself, `ba name` to the address. A label needs the whole program (`assemble`,
two passes, at most 64 labels); a single line takes `br #n` (n instructions on from the
branch, negative back) or `ba #n`, and that is how an instruction prints. Modifiers
`.nosched .allinst .anyinst` (the last two only without a predicate).

## What libusc's `USE_INST` takes

`USE_INST` (256 bytes): opcode, flags 1–3, test, 11 arguments of (number, type, flags, index,
named-register link). Flag bits found by probing:

- flags 1: bit 0 skip-invalid, 2 unknown (`.f2`), 3 no-schedule, 4–8 repeat count, 9–12
  write mask, 13–16 predicate (`USEASM_PRED_*`), 17 the end of the program (`.end`). Bit 1 is
  rejected everywhere on this core; bit 25 is dual issue (it follows `psNext`). Bits 2 and 17
  were first named the other way round; the GPU settled it (docs/gpu-render.md): a pixel
  program ending with bit 17's encoding ends, as `libGLESv2`'s own programs and its clear's
  `emitvertex` do, and one with bit 2's never does.
  Bit 30 is a test: the instruction also writes a predicate, as `USE_INST`'s test word says.
- flags 2: bit 8 scale (`vpck`).
- the test word (`uTest`, its enumerations in the DWARF): the sign test (`USEASM_TEST_SIGN_*`:
  any 0, negative 1, positive 2) in bits 1:0, the zero test (`USEASM_TEST_ZERO_*`: any 0, zero
  1, not zero 2) in 3:2, the two combined with and (bit 4) or or, the channel select
  (`USEASM_TEST_CHANSEL_*`: c0..c3, and-all 4, or-all 5, and02 6, or02 7, per channel 8) in 8:5,
  the mask type (`USEASM_TEST_MASK_*`, none for a predicate) in 11:9. libusc's `SETPGT`..
  `SETPNEQ` (170–175) are not instructions of this core: `UseAssembleInstruction` rewrites
  them to `FSUB` with a test (which this core rejects) and so gives the conditions their
  meaning: gt positive and not zero (0x1a), ge positive or zero (6), eq zero (0x14), lt negative
  and not zero (0x19), le negative or zero (5), ne not zero (0x18). Those are `.tgt`.. `.tne`.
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
- **The packs** (01000, `EncodeVecPackInstruction`; libusc's `VPCK*`, 302–355):
  `vpck<d><s> d, s, swizzle`, from F32 `vpck<d>f32 d, a, b, swizzle`. The formats U8 0, S8 1,
  O8 2, U16 3, S16 4, F16 5, F32 6, C10 7: the destination's at w1[8:6], the source's at
  w1[11:9]. There are 54 pairs: to U8, S8, O8, U16 or S16 from any but C10; to F16 or F32 from
  any; to C10 from F16, F32 or C10. Dest w0[27:21] (32 bits, not a pair), mask w1[5:2];
  long predicate w1[26:24], skip-invalid w1[23], no-schedule w1[22], `.f2` w1[20], end
  w1[18], repeat − 1 w1[15:12] (up to 16). `.scale` w0[18], only between an integer format
  (C10 counts as one) and a float.
  The sources: from F32 two pairs, x, y from slot 1 (w0[13:8]), z, w from slot 2 (w0[6:1]);
  from F16 or C10 one pair in slot 1 (w0[13:8]), its two registers' halves or lanes x, y, z,
  w; from an integer format one register in slot 1 (w0[13:7]), lanes x, y only from 16 bits.
  With one source, slot 2 is the immediate 0 (w0[29], w1[16]).
  The selects (the swizzle, x..w each): slot 0 w0[1:0] (from F32 w0[0] and w0[7]), 1
  w0[17:16], 2 w0[15:14], 3 w0[20:19]. **Sparse** (float to float, a float and C10, U8 and a
  float with `.scale`): each written lane's select in its own slot, any mask (to F32 lanes x
  and y). **Otherwise** the written lanes' selects in consecutive slots, two at most: to U8,
  S8, O8 or C10 any mask but three lanes, and four only if the third and fourth selects repeat
  the first two (`abab`); to U16, S16 or F16 lanes x and y; to F32 lane x alone. To F32 the
  lanes are registers d and d + 1; to 16 bits, halves; to bytes, bytes; to C10, 10 bits each.
  Measured on the GPU (docs/gpu-render.md, "Packs"): float to integer rounds to the nearest,
  ties to even, and saturates; C10 is a signed 10-bit lane with 1.0 = 0xff.
  libusc's older `PCK*` and `UNPCK*` (20–78, `EncodePackInstruction`) are for cores without
  the vector unit: it rejects them when the core `SupportsVEC34`, as this one does.
- **Dual issue** (00100 three lanes, 00101 four: the mode is in the opcode;
  `EncodeDualIssueVectorInstruction`, libusc's `VMAD3`..`VMOV4` 261–274 and `FMAD` 0, `FRCP` 4,
  `FRSQ` 5, `FLOG` 6, `FEXP` 7, `FMUL` 165, `FADD` 166, `FSUBFLR` 207, the second linked as the
  first's `psNext` with flags-1 bit 25, the source configuration in flags-3 bits 24–25, three
  lanes flags-3 bit 26). Which operations pair is a table (`g_aabValidVectorDualIssue`, 20
  first × 13 second; `vmad` is never second); a three-lane operation never pairs with a
  four-lane one, and a scalar operation with the extension bit (`fmad fadd fmul fsubflr fexp
  flog` first) only in three-lane mode. The first's operation w1[14:12] (extension w1[22]),
  the second's w0[20:18] (extension w1[11]). One operation writes an internal register: its
  number w0[29:28], mask x, y, z w0[9:7] and w w1[22] (four lanes only); w1[10] when that is
  the second. The other writes the unified store: w0[27:21] (a pair for a vector result, up
  to r246 or pa254), bank w1[1:0] (o 1, pa 2), the mask fixed (x; xy for F16 or a vector
  result; xyzw both). The sources: each operation's take slots from the source configuration
  (w0[17:16]) by two tables (`g_aapeDualIssueVectorPrimaryMap`, `...SecondaryMap`): the
  internal slots GPI0 (number w0[11:10], swizzle w1[9:6]), GPI1 (w0[13:12], swizzle w1[5:2],
  extended w1[20], negate w1[26]), GPI2 (w0[15:14], its register as it is; when the first
  operation has one source it must be i2 and is not encoded), and one unified store slot
  (w0[6:0], a pair w0[5:0] up to r124 in every bank for a vector, the bank w0[31:30];
  negate w1[15]; absolute w0[14] and extended swizzle w0[15] only when the first operation
  has one source; swizzle w1[19:16]). A scalar operation's source gives its component as the
  swizzle code. The swizzles, four lanes: `xxxx yyyy zzzz wwww xyzw yzww xyzz xxyz xyxy xywz
  zxyw zwzw 0000 hhhh 1111 2222`, extended `yzxw zwxy xzwy yyww wyzw wzwz xyzx zzww xwzx yyyx
  yyyz - yzxz xxyy xzww xyz1`; three lanes (w any): `xxx yyy zzz www xyz yzw xxy xyx yyx yyz
  zxy xzy 000 hhh 111 222`, extended `xyy yxy xxz yxx xy0 x10 - yzx zyx zzy xy1`. Short
  predicate w1[25:24], skip-invalid w1[23], F16 w1[21]; libusc takes no-schedule and encodes
  nothing for it. Measured on the GPU (docs/gpu-render.md, "Dual issue"): both operations
  read the internal registers as they were before the pair.
- **Samples** (11100): `smp1d/2d/3d` and their `bias`, `replace` and `grad` forms (libusc's
  `SMP*D`, `SMP*DBIAS`, `SMP*DREPLACE`, `SMP*DGRAD`, opcodes 111–122): `smp2dbias d, coord,
  state, lod, drc`. Dest w0[27:21] (temp, or primary w1[7]); coord pair w0[20:14] with its bank
  w1[2] (primary), w1[18] (output), both (secondary), its format w1[4:3] (F32 0, F16 1, C10 2);
  state slot 1 pair w0[13:7]; the level-of-detail operand (bias, level, or the gradients) slot 2
  pair w0[6:0], and without one (the plain forms) slot 2 holds the immediate 0 (w0[29], w1[16]);
  DRC w1[0]; dimensions − 1 w1[11:10]; mode w1[9:8] (none 0, bias 1, replace 2, gradient 3);
  result format w1[15:14] (none 0, F16 2, F32 3); data w1[5], info w1[6], minpack w1[19];
  repeat n: w1[21] | (n − 1) << 12, up to 4; no-schedule w1[22].
- **Vector test** (01001, `EncodeTestInstruction`): the two-source vector instructions with a
  test. The ALU operation w0[17:14]: `vadd` 2 (with −b 0xe, libusc's `VSUB`, which is otherwise
  rejected), `vfrc` 3, `vdp` 8, `vmin` 9, `vmax` 0xa, `vdsx` 0xb, `vdsy` 0xc, `vmul` 0xd. Dest
  pair w0[27:21] (7-bit pair fields, as the complex instructions'), written back w0[20]; `_`
  is the bank bits w1[19] and w1[0] with w0[20] clear. a slot 1 pair w0[13:7], its swizzle
  the identity only, −a w1[18]; b slot 2 pair w0[6:0] (no immediate), swizzle `xyzw` or
  `xxxx` (w1[14]), −b only on `vadd`; no absolute values. F32 w1[15]. The test: sign w1[11:10],
  zero w1[9:8], and w1[7], channel select w1[6:4] (per channel 6; and02 and or02 rejected), the
  predicate written w1[3:2]. Long predicate at w1[26:24]; no `.end`; repeat − 1 at w1[13:12]
  up to 4; repeated or per channel, the predicate written must be p0; mask x only.
- **Branches** (11111, `EncodeBranchInstruction`): `br` (`USEASM_OP_BR`, 150) and `ba`
  (`BA`, 149). The target at w0[19:0]: `br` the offset from the branch itself, two's
  complement, −2^19..2^19 − 1; `ba` the address (libusc adds `uCodeOffset`), up to 2^20 − 1.
  w1 = 0xf8000000 | relative << 6; long predicate at w1[26:24] (not `pn`); no-schedule
  w1[11]; `USEASM_OPFLAGS3_ALLINSTANCES` w0[20], `ANYINSTANCES` w0[21], only without a
  predicate. libusc also takes flags-1 bits 18 (w1[23]), 19 (w1[9]) and 22 (w1[10]),
  `SYNCENDNOTTAKEN` (w1[23] and w1[12]) and `PWAIT` (w1[13]): not covered (their flags-1
  names are not in the DWARF; bit 19 may be a call's save-link).
- **Bitwise** (`EncodeBitwiseInstruction`): `and`, `or` (01010), `xor` (01011), `shl`, `rol`
  (01100), `shr`, `asr` (01101); the second of each pair w1[3]. `d, a, b`: dest w0[27:21],
  a slot 1 (w0[13:7]), b slot 2 (w0[6:0]), each 32 bits, the bank as the other
  instructions'; b complemented w1[11]. b may be an immediate of 16 bits rotated: libusc
  rotates the value right until it fits in 16 bits and puts the count at w1[10:6] (the
  hardware rotates it back), or failing that its complement with w1[11] turned over; the 16
  bits at w0[6:0], w0[20:14] and w1[5:4], with w0[29] and w1[16] set. Long predicate
  w1[26:24], skip-invalid w1[23], no-schedule w1[22], `.f2` w1[20], end w1[18], repeat − 1
  w1[15:12] (up to 16). No mask. Measured on the GPU, all seven: a shift by an immediate or
  a register, the count from b, the value from a (docs/gpu-render.md, "Bitwise").
- **`ima16`** (10100, `EncodeIMA16Instruction`): d = a × b + c in two 16-bit lanes (measured:
  0x00030002 × 0x00050007 gives 0x000f000e; no carry between the lanes, no saturation). a
  slot 0 (w0[20:14]; r or pa, pa at w1[2]), b slot 1, c slot 2; b and c immediates of 7
  bits, −64..63, applied to both lanes; −c w1[21]; `.signed` (flags-2 0x1000) w1[11];
  predicate w1[26:25] (p0 1, p1 2, !p0 3: neither `vmad`'s nor the long ones); skip-invalid
  w1[23], no-schedule w1[22], end w1[18]; repeat − 1 w1[14:12], up to 8. libusc's
  shorthands encode as it: `iadd16 d, a, b` (a × #1 + b), `isub16` (a × #1 − b; −b given,
  it adds), `imul16` (a × b + #0), signed; `iaddu16`, `isubu16`, `imulu16` unsigned.
  b and c may be a byte of each lane: `.u8`, `.s8`, `.o8` (`USEASM_INTSRCSEL_U8` 0x1e, `S8`,
  `O8`; b's format at w1[7:6], c's at w1[9:8], 16 bits 0, then 1, 2, 3), a register's byte
  `.lo` or `.hi` (b w1[20], c w1[5]): `ima16 r0, r1, r2.u8.hi, r3.s8.lo`; an immediate's
  format as a suffix, `#100.u8` (0..127 in U8, −64..63 otherwise). Measured
  (`gpu_render_test` probes 64–70, r2 = 0xf0e08890, × 1): `.u8.lo` 0x00e00090 (each lane's
  low byte), `.u8.hi` 0x00f00088, `.s8.lo` 0xffe0ff90 (sign-extended), `.o8.lo` 0x00600010
  (the byte − 128); c the same; `#100.u8` 100 and `#-1.s8` −1 in each lane. Not covered: flags-2 0x400 (w1[10]), the
  destination's flag 2 (w1[24]), the flags-2 field at bits 15..16 (w1[4:3]; libusc names it
  a destination shift).
- **`imae`** (10101, `EncodeIMAEInstruction`): d = a × b + c, 32 bits, a and b 16-bit halves
  (`.hi`: a w1[24], b w1[21]; b may be an immediate, 0..127, −64..63 with `.signed`), c a
  half (`.hi` w1[20]) zero-extended, `.s16` sign-extended, or `.u32` all 32 bits (or an
  immediate, −64..63, sign-extended); the format at w1[7:6] (0, 1, 2). `.signed` w1[11]
  (measured: 0xfffe × 3 gives −6, 0x2fffa without). Slots, predicate, repeat as `ima16`'s.
  Carry: `.cout` (`USEASM_INTSRCSEL_COUTENABLE`, w1[8]) writes the carry out of the sum to
  the carry register, `.cin` (`CINENABLE`, w1[9]) adds it in; the register i0, or i1 with
  `.i1` (w1[15]; libusc takes and ignores it without a carry, ours refuses that):
  `imae.u32.cout r0, r4.lo, r5.lo, r6` then `imae.u32.cin r1, r7.lo, r8.lo, r9` (a 32-bit
  sum's carry into the next word). Measured (probes 60–63): 0xffff × 0xffff + 0xffffffff
  gives 0xfffe0000 and a carry, which `.cin` adds as 1 (0 without overflow), through i0
  and i1 alike, kept from one instruction to the next. Not covered: flags-2 0x400 (w1[10]);
  the shift at w1[5:3].
- **`phas`** (11111 0x7a): two immediates in slots 1 (w0[13:7]) and 2 (w0[6:0]); w1 =
  0xfa430000, no-schedule w1[11], end w1[19].
- **`phasimm #next, #temps`** (libusc's `PHASIMM`, `EncodePHASInstruction`): w1 = 0xfa440000
  (w1[18] the immediate form); the next phase's address in instructions at w0[19:0], its
  temporaries (by fours, up to 1020) / 4 at w1[7:0]; the rate w1[12:11] (`USEASM_INTSRCSEL_`
  PIXEL 0, SELECTIVE 1 `.selective`, SAMPLE 2 `.sample`), the wait w1[10:8] (none 0, PT 1
  `.waitpt`, VCULL 2 `.waitvcull`, END 7 `.waitend`), PERINSTANCE w1[13] `.perinst` (else
  PARALLEL), end w1[19]; no no-schedule. libGLESv2's programs start with `phasimm.waitend
  #0, #0` (0xfa440700), its `phas.end` nop is `phasimm.end.waitend #0, #0` (0xfa4c0700).
- **`vmov.<format> d, s`** (00111, `EncodeVecMovInstruction`, libusc's `VMOV`): dest
  w0[23:18], source slot 1 w0[11:6] (6-bit fields: one register for `.u8 .i16 .i32`, a pair
  halved for `.c10 .f16 .f32`, constants and immediates as they are); the format w1[10:8]
  (U8 0, I16 1, I32 2, C10 3, F16 4, F32 5: libusc's `IMOVC_U8` flags-1 bit 1, `IMOVC_I16`
  flags-2 0x80000, `_I32` 0x100000, `IMOVC` (F32) 0x200000, `_C10` 0x800000, F16 flags-1
  0x4000000); the mask w0[27:24] (xyzw 0xf but for F16: xy 1, zw 4, xyzw 5; F32: x 1, y 2,
  xy 3); the swizzle w1[6:3], the table of the two-source vector instructions' second source,
  `xyzw` only but in F16 and F32; no source modifiers; long predicate w1[26:24], skip-invalid
  w1[23], `.f2` w1[20], end w1[18], no-schedule w1[11], repeat − 1 w1[13:12] up to 4. One
  format a line (libusc takes several and picks one). libGLESv2's vertex programs set o3 to
  1.0 with it: `vmov.skipinv.f32 o2.y, c3.xxxx` (c3, the hardware constant 1.0).
- **`vmovc.<format>.<cond> d, t, a, b, swizzle`**, **`vmovcu8`** (libusc's `VMOVC` 276,
  `VMOVCU8` 277): `vmov`'s word with w1[15:14] 1 (`vmovc`) or 2 (`vmovcu8`); per lane a where
  the test of t holds, else b (libusc's reading). t at w0[17:12], a temporary or (w1[2]) a
  primary, halved as the others; `vmovcu8`'s t takes component x or z (w1[21]); a in slot 1
  (w0[11:6]), b in slot 2 (w0[5:0], its banks w0[29:28], w1[16]); the swizzle a bare operand,
  the same table and rule as `vmov`'s. Conditions `.teq` 0, `.tne` w1[7], `.tlt` w1[22], `.tle`
  both; no channel select, no source modifiers, no predicate written. Not measured on the
  GPU.
- **`wdf drc`** (11111 0x79): waits for a sample's data; w0 = 0, w1 = 0xf9200000 | drc,
  no-schedule w1[11].
- **`emitstate`, `emitvertex`**: w0 = 0xa0000000, the first immediate (two bits) w1[1:0], the
  second w0[13:7] (state) or w0[6:0] (vertex); w1 = 0xfb234000 | vertex << 12; no-schedule
  w1[11], end w1[18], free-partition w0[21].

## What the sources read (measured)

From `gpu_render_test`'s probes 71–89 (constants into registers, the result read back):

- **Hardware constants.** The `c` bank holds `libusc`'s table (`g_asVecHardwareConstants`: 64
  pairs; read out of the blob, `GetHardwareConstantValueu`, `IsSwizzledHardwareConstant`). A
  vector source `cN` is pair N, lanes x and y: `vadd r0, r2, c8` gives 512.0, 1024.0, `c9`
  2048.0, 4096.0 (odd N as well); its z and w read 0. `mov pa0, cN` reads pair N's first
  (`c3` 1.0, `c44` 0x39a83da8, `c63` 0x7fff7fff). Measured in `vadd`'s second slot, `vmul`'s
  first, `vmad`'s second and third. Useful pairs: c0 (0, 0), c1 (0, 1), c2 (1, 0), c3 (1, 1),
  c4..c11 the powers of two 2..2^15, c12..c19 ½..2^-16, c20 (e, 1/e), c21 (√2, 1/√2), c22 (π,
  π/2), c31 (0.5, 1.0); 50..55 reserved.
  Read negated (`-cN`, the source's negate modifier) where a constant is not in the table but
  its negation is: `vadd r4.x, -c1.yyyy, r4.xxxx` takes 1 (the first slot), `vadd.tgt _, p0,
  r0, -c2.xxxx` tests against 1 (the second): probes 133–138 and the branch scenes' loops
  (the compiler's −1, −0.5, −8 no longer loaded).
- **A vector source's width.** The two-source instructions' first source reads four
  registers from its number (`vadd r4, r0.zwzw, r6` reads r2, r3), as a dual-issue unified
  store source does. `vmad`'s sources read z and w as 0, in each slot (`vmad r4, r0.wwww, r0,
  r6` gives 0): a pair only. The two-source instructions' second source not measured for
  temporaries (a constant's z, w there read 0).
- **The second source** of the two-source instructions reads a pair: a temporary's z and w
  read 0 there (`vadd r4, r6, r0.zwzw` and `vmul r4, r6, r0.wwww` give 0; probes 92, 93).
- **`vdp`** sums four lanes (`vdp r0, r0, r4.xyxy` with 1, 2, 3, 4 and 16, 32: 256) into x
  and y: its first source four registers, its second a pair, z and w 0, and those products
  are made (r2 infinite gives NaN, 0x7fffffff; probes 90, 91, 95, 96). A dot of two lanes
  from it is wrong where the next registers hold an infinity or a NaN.
- **`vdp`'s arithmetic** (and `vdp4`'s in a dual-issue pair, B four registers from the
  unified store, negated with `-r4`): the products are not rounded, the sum is wider than a
  float but not exact, rounded once, ties up. (1 + 2^-12, 1)·(1 + 2^-12, −1): 2^-11 + 2^-24
  (`vmul` then `vadd`: 2^-11 + 2^-23); (2^24, 1, 1, −2^24)·1: 2 (in floats 0); (2^60, 1,
  −2^60)·1: 0; (1, 2^-24)·1: 1 + 2^-23 (a tie, up); (−1, −1, −1, −1)·0: −0. `vdp3` leaves w
  out (an infinite w gives 272, not NaN). A paired `vdp4` to r0 writes r0 only. So a dot by
  `vdp` is not bit for bit the `vmul`/`vmad` one. Probes 102 to 112. A paired `vdp4` or
  `vdp3` writes an odd register as well (r7, read back as `r6.yyyy`); `vdp3` reads neither
  source's w (B's w the unused result of the pair before, the dot right). The compiler's
  `dot` (probes 152 to 159).
- **Rounding.** `vadd` to the nearest, ties to even (1 + 2^-24: 1.0). `vmul` to the nearest,
  ties up ((1 + 2^-12)^2: 1 + 2^-11 + 2^-23, not to even; 1 + 2^-12 + 2^-13 + 2^-25, not a
  tie: 1 + 2^-12 + 2^-13). `vmad` is not fused: its product rounded as `vmul`'s, then its
  sum as `vadd`'s ((1 + 2^-12)^2 − 1: 2^-11 + 2^-23; fused it would be 2^-11 + 2^-24).
  Probes 94, 97 to 101. So `vmul` then `vadd` and `vmad` agree.
- An instruction reads its sources before it writes, lanes crossed included (`vmul r0,
  r0.yxwz, r2`: probes of `exynos_5410_usc`).

## Known gaps

- `libGLESv2`'s hand-written code sets bits libusc's assembler never does (its clear program's
  `mov o0, pa0` is 0x50a50009 where libusc's `mov.skipinv.end` gives 0x50850009, bit 21; see
  "Words by other hands"): those words have no text and are written `.words w0, w1`.
- Tests: the complex instructions' (`vrcp` and the like take one too) and the integer and
  bitwise ones' (libusc's `rlp`, a rotate through a predicate, too), the test mask forms (`USEASM_TEST_MASK_BYTE/PREC/NUM`: opcode 01111, a mask
  written instead of a predicate), the flags-2 bit 0 a test takes (w1[21], meaning unknown).
  What each condition does is libusc's reading, measured on the GPU for `vadd` with −b,
  channel 0 (docs/gpu-render.md, "A predicate"); the other channel selects are not.
- Dual issue: an all-scalar pair (`frcp` first and the like) is always encoded in four-lane
  mode, though libusc takes it in three-lane mode too.
- Not covered yet: the branches' other flags (above), labels resolved by libusc
  (its fixups: the oracle answers every label at once),
  the integer instructions above and `ima8`, `ima32`, `adif`, the 8-bit and 32-bit
  shorthands (`iadd8`, `isub32`), the packs' internal registers (`i0`..), data formats other than F32
  (but a sample's coordinates), index registers, globals, and the internal
  registers outside a dual-issue pair. libusc also lets a sample write r124–r127, which `encode` refuses.

## Adding an instruction

1. Find its opcode and arguments: `python -I tools/libusc.py --info N` gives the argument count;
   try types until it accepts (a rejection's address leads to the check in Ghidra or objdump).
2. Map it: `tools/usse_probe.py ... --map` and `--what flags,argflags,index`; for swizzles,
   enumerate all 4096 through `libusc.Usc().assemble`.
3. Add it to `Op` (name, roles, default mask, `useasm`), `encode` and the generator if it needs
   special operands, then `usse diff --op name` until DIFFER and TOO-LAX are zero.
4. Regenerate `exynos_5410_usse/tests/libusc_vectors.txt` (`diff --vectors`).
