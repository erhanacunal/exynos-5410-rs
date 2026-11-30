//! The instructions, their operands and modifiers, independent of the encoding.

/// The most operands an instruction has here (the text's; `useasm` adds its swizzle and
/// format arguments to these).
pub const MAX_ARGS: usize = 5;

/// The instructions this assembler knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// `mov d, s`: copies a 32-bit register.
    Mov,
    /// `limm d, #v`: a 32-bit immediate.
    Limm,
    /// `vmad d, a, b, c`: d = a × b + c, two single-precision lanes (x, y).
    Vmad,
    /// `vmul d, a, b`: d = a × b.
    Vmul,
    /// `vadd d, a, b`: d = a + b.
    Vadd,
    /// `vfrc d, a, b`: the fraction (a − floor(b)).
    Vfrc,
    /// `vdsx d, a, b`: the derivative in x.
    Vdsx,
    /// `vdsy d, a, b`: the derivative in y.
    Vdsy,
    /// `vmin d, a, b`.
    Vmin,
    /// `vmax d, a, b`.
    Vmax,
    /// `vdp d, a, b`: the dot product.
    Vdp,
    /// `vrcp d, s`: 1 / s, of one component.
    Vrcp,
    /// `vrsq d, s`: 1 / √s.
    Vrsq,
    /// `vlog d, s`: log₂ s.
    Vlog,
    /// `vexp d, s`: 2^s.
    Vexp,
    /// `vmov.<format> d, s`: a vector copied through a swizzle, in one of six data formats
    /// (`.u8 .i16 .i32` one register, all of it; `.c10 .f16 .f32` a pair, the lanes the
    /// mask writes: `.f16` xy, zw or xyzw, `.f32` x, y or xy).
    Vmov,
    /// `vmovc.<format>.<cond> d, t, a, b, swizzle`: per lane, a where the test of t holds,
    /// else b (`.teq .tne .tlt .tle`); t a temporary or primary pair; formats as `vmov`'s.
    Vmovc,
    /// `vmovcu8.<format>.<cond> d, t, a, b, swizzle`: as `vmovc`, t's test on its bytes
    /// (libusc's `VMOVCU8`); t's component x or z.
    Vmovcu8,
    /// `vpck<d><s> d, s, swizzle` (`vpcku8f32 d, a, b, swizzle` from F32, which reads two
    /// pairs: x, y of `a`, z, w of `b`): the lanes of `s` in format `s`, picked by the
    /// swizzle, converted to format `d` into the lanes of `d` the mask writes. With `.scale`
    /// (between an integer format and a float), the integer range is 0.0..1.0 (−1.0..1.0
    /// signed). Only the pairs [`PackFormat::pairs`] lists.
    Vpck(PackFormat, PackFormat),
    /// `smp1d d, coord, state, drc`: a texture sample.
    Smp1d,
    /// `smp2d d, coord, state, drc`.
    Smp2d,
    /// `smp3d d, coord, state, drc`.
    Smp3d,
    /// `smp1dbias d, coord, state, lod, drc`: a sample with a level-of-detail bias from `lod`.
    Smp1dbias,
    /// `smp2dbias d, coord, state, lod, drc`: a sample with a level-of-detail bias from `lod`.
    Smp2dbias,
    /// `smp3dbias d, coord, state, lod, drc`: a sample with a level-of-detail bias from `lod`.
    Smp3dbias,
    /// `smp1dreplace d, coord, state, lod, drc`: a sample at the level of detail `lod`.
    Smp1dreplace,
    /// `smp2dreplace d, coord, state, lod, drc`: a sample at the level of detail `lod`.
    Smp2dreplace,
    /// `smp3dreplace d, coord, state, lod, drc`: a sample at the level of detail `lod`.
    Smp3dreplace,
    /// `smp1dgrad d, coord, state, grad, drc`: a sample with the gradients `grad` (the coordinates' derivatives in x and y).
    Smp1dgrad,
    /// `smp2dgrad d, coord, state, grad, drc`: a sample with the gradients `grad` (the coordinates' derivatives in x and y).
    Smp2dgrad,
    /// `smp3dgrad d, coord, state, grad, drc`: a sample with the gradients `grad` (the coordinates' derivatives in x and y).
    Smp3dgrad,
    /// `wdf drc`: waits for the data a sample returns through the counter `drc`.
    Wdf,
    /// `phas #a, #b`: a phase.
    Phas,
    /// `phasimm #next, #temps`: the end of a phase, the next one's address (in instructions)
    /// and temporaries (a multiple of 4, up to 1020) given; its rate (`.sample`, `.selective`,
    /// per pixel without), what it waits for (`.waitpt`, `.waitvcull`, `.waitend`, nothing
    /// without) and `.perinst` (else the instances in parallel) as modifiers.
    Phasimm,
    /// `emitstate #a, #b`: emits the state (the MTE's).
    Emitstate,
    /// `emitvertex #a, #b`: emits the vertex.
    Emitvertex,
    /// `br label` (or `br #n`): a branch relative to itself, n instructions on (back if
    /// negative).
    Br,
    /// `ba label` (or `ba #n`): a branch to instruction n of the program.
    Ba,
    /// `and d, a, b`: a & b.
    And,
    /// `or d, a, b`: a | b.
    Or,
    /// `xor d, a, b`: a ^ b.
    Xor,
    /// `shl d, a, b`: a shifted left by b.
    Shl,
    /// `shr d, a, b`: a shifted right by b, zeros in.
    Shr,
    /// `asr d, a, b`: a shifted right by b, the sign in.
    Asr,
    /// `rol d, a, b`: a rotated left by b.
    Rol,
    /// `ima16 d, a, b, c`: a × b + c on 16-bit integers (`.signed`; c may be negated).
    Ima16,
    /// `imae d, a.lo, b.hi, c`: a × b + c, a and b 16-bit halves, c a half (`.s16`, zero-extended without) or 32 bits (`.u32`).
    Imae,
    /// `iadd16 d, a, b`: `ima16.signed d, a, #1, b`.
    Iadd16,
    /// `isub16 d, a, b`: `ima16.signed d, a, #1, -b`.
    Isub16,
    /// `imul16 d, a, b`: `ima16.signed d, a, b, #0`.
    Imul16,
    /// `iaddu16 d, a, b`: `ima16 d, a, #1, b`.
    Iaddu16,
    /// `isubu16 d, a, b`: `ima16 d, a, #1, -b`.
    Isubu16,
    /// `imulu16 d, a, b`: `ima16 d, a, b, #0`.
    Imulu16,
    /// `vmad3`: a × b + c, three lanes; only in a dual-issue pair ([`Inst::second`]).
    Vmad3,
    /// `vmad4`: a × b + c, four lanes; only in a dual-issue pair ([`Inst::second`]).
    Vmad4,
    /// `vdp3`: the dot product of three lanes; only in a dual-issue pair ([`Inst::second`]).
    Vdp3,
    /// `vdp4`: the dot product of four lanes; only in a dual-issue pair ([`Inst::second`]).
    Vdp4,
    /// `vmul3`: a × b, three lanes; only in a dual-issue pair ([`Inst::second`]).
    Vmul3,
    /// `vmul4`: a × b, four lanes; only in a dual-issue pair ([`Inst::second`]).
    Vmul4,
    /// `vadd3`: a + b, three lanes; only in a dual-issue pair ([`Inst::second`]).
    Vadd3,
    /// `vadd4`: a + b, four lanes; only in a dual-issue pair ([`Inst::second`]).
    Vadd4,
    /// `vssq3`: the sum of the squares of three lanes; only in a dual-issue pair ([`Inst::second`]).
    Vssq3,
    /// `vssq4`: the sum of the squares of four lanes; only in a dual-issue pair ([`Inst::second`]).
    Vssq4,
    /// `vmov3`: a copy of three lanes; only in a dual-issue pair ([`Inst::second`]).
    Vmov3,
    /// `vmov4`: a copy of four lanes; only in a dual-issue pair ([`Inst::second`]).
    Vmov4,
    /// `fmad`: a × b + c, one float; only in a dual-issue pair ([`Inst::second`]).
    Fmad,
    /// `fadd`: a + b, one float; only in a dual-issue pair ([`Inst::second`]).
    Fadd,
    /// `fmul`: a × b, one float; only in a dual-issue pair ([`Inst::second`]).
    Fmul,
    /// `fsubflr`: a − floor(b), one float; only in a dual-issue pair ([`Inst::second`]).
    Fsubflr,
    /// `frcp`: 1 / a; only in a dual-issue pair ([`Inst::second`]).
    Frcp,
    /// `frsq`: 1 / √a; only in a dual-issue pair ([`Inst::second`]).
    Frsq,
    /// `fexp`: 2^a; only in a dual-issue pair ([`Inst::second`]).
    Fexp,
    /// `flog`: log₂ a; only in a dual-issue pair ([`Inst::second`]).
    Flog,
}

/// What each operand of an instruction is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// A register written, with a write mask.
    Dest,
    /// A register read (with negate and absolute value where the instruction has them).
    Src,
    /// A register read through a four-component swizzle.
    VecSrc,
    /// A register read, one component of it.
    CompSrc,
    /// An immediate value.
    Imm,
    /// A data-return counter (`drc0`, `drc1`).
    Drc,
    /// A bare swizzle (`xyzw`).
    Swizzle,
    /// The predicate a test writes (`p0`..`p3`).
    PredDest,
    /// A branch's target: a label, or an immediate (relative for `br`, absolute for `ba`).
    Target,
    /// A register read, one 16-bit half of it (`r0.lo`, `r0.hi`) or the whole; or an
    /// immediate (`imae`'s sources).
    HalfSrc,
}

impl Op {
    /// Whether it is one of `ima16`'s shorthands (`iadd16` .. `imulu16`).
    pub const fn int16(self) -> bool {
        matches!(
            self,
            Op::Iadd16 | Op::Isub16 | Op::Imul16 | Op::Iaddu16 | Op::Isubu16 | Op::Imulu16
        )
    }

    /// Whether it is one of the bitwise instructions (`and` .. `rol`).
    pub const fn bitwise(self) -> bool {
        matches!(
            self,
            Op::And | Op::Or | Op::Xor | Op::Shl | Op::Shr | Op::Asr | Op::Rol
        )
    }

    /// How many: 68, and the 54 packs.
    pub const COUNT: usize = Op::PLAIN + PackFormat::PAIRS.len();
    /// Those not packs.
    const PLAIN: usize = 72;

    /// All of them, in order (the packs as [`PackFormat::PAIRS`] lists them).
    pub const ALL: [Op; Op::COUNT] = {
        const PLAIN: [Op; Op::PLAIN] = [
            Op::Mov,
            Op::Limm,
            Op::Vmad,
            Op::Vmul,
            Op::Vadd,
            Op::Vfrc,
            Op::Vdsx,
            Op::Vdsy,
            Op::Vmin,
            Op::Vmax,
            Op::Vdp,
            Op::Vrcp,
            Op::Vrsq,
            Op::Vlog,
            Op::Vexp,
            Op::Vmov,
            Op::Vmovc,
            Op::Vmovcu8,
            Op::Smp1d,
            Op::Smp2d,
            Op::Smp3d,
            Op::Smp1dbias,
            Op::Smp2dbias,
            Op::Smp3dbias,
            Op::Smp1dreplace,
            Op::Smp2dreplace,
            Op::Smp3dreplace,
            Op::Smp1dgrad,
            Op::Smp2dgrad,
            Op::Smp3dgrad,
            Op::Wdf,
            Op::Phas,
            Op::Phasimm,
            Op::Emitstate,
            Op::Emitvertex,
            Op::Br,
            Op::Ba,
            Op::And,
            Op::Or,
            Op::Xor,
            Op::Shl,
            Op::Shr,
            Op::Asr,
            Op::Rol,
            Op::Ima16,
            Op::Imae,
            Op::Iadd16,
            Op::Isub16,
            Op::Imul16,
            Op::Iaddu16,
            Op::Isubu16,
            Op::Imulu16,
            Op::Vmad3,
            Op::Vmad4,
            Op::Vdp3,
            Op::Vdp4,
            Op::Vmul3,
            Op::Vmul4,
            Op::Vadd3,
            Op::Vadd4,
            Op::Vssq3,
            Op::Vssq4,
            Op::Vmov3,
            Op::Vmov4,
            Op::Fmad,
            Op::Fadd,
            Op::Fmul,
            Op::Fsubflr,
            Op::Frcp,
            Op::Frsq,
            Op::Fexp,
            Op::Flog,
        ];
        let mut all = [Op::Mov; Op::COUNT];
        let mut k = 0;
        while k < Op::PLAIN {
            all[k] = PLAIN[k];
            k += 1;
        }
        while k < Op::COUNT {
            let (d, s) = PackFormat::PAIRS[k - Op::PLAIN];
            all[k] = Op::Vpck(d, s);
            k += 1;
        }
        all
    };

    /// The mnemonic.
    pub const fn name(self) -> &'static str {
        match self {
            Op::Mov => "mov",
            Op::Limm => "limm",
            Op::Vmad => "vmad",
            Op::Vmul => "vmul",
            Op::Vadd => "vadd",
            Op::Vfrc => "vfrc",
            Op::Vdsx => "vdsx",
            Op::Vdsy => "vdsy",
            Op::Vmin => "vmin",
            Op::Vmax => "vmax",
            Op::Vdp => "vdp",
            Op::Vrcp => "vrcp",
            Op::Vrsq => "vrsq",
            Op::Vlog => "vlog",
            Op::Vexp => "vexp",
            Op::Vmov => "vmov",
            Op::Vmovc => "vmovc",
            Op::Vmovcu8 => "vmovcu8",
            Op::Vpck(d, s) => VPCK_NAMES[d as usize][s as usize],
            Op::Smp1d => "smp1d",
            Op::Smp2d => "smp2d",
            Op::Smp3d => "smp3d",
            Op::Smp1dbias => "smp1dbias",
            Op::Smp2dbias => "smp2dbias",
            Op::Smp3dbias => "smp3dbias",
            Op::Smp1dreplace => "smp1dreplace",
            Op::Smp2dreplace => "smp2dreplace",
            Op::Smp3dreplace => "smp3dreplace",
            Op::Smp1dgrad => "smp1dgrad",
            Op::Smp2dgrad => "smp2dgrad",
            Op::Smp3dgrad => "smp3dgrad",
            Op::Wdf => "wdf",
            Op::Phas => "phas",
            Op::Phasimm => "phasimm",
            Op::Emitstate => "emitstate",
            Op::Emitvertex => "emitvertex",
            Op::Br => "br",
            Op::Ba => "ba",
            Op::And => "and",
            Op::Or => "or",
            Op::Xor => "xor",
            Op::Shl => "shl",
            Op::Shr => "shr",
            Op::Asr => "asr",
            Op::Rol => "rol",
            Op::Ima16 => "ima16",
            Op::Imae => "imae",
            Op::Iadd16 => "iadd16",
            Op::Isub16 => "isub16",
            Op::Imul16 => "imul16",
            Op::Iaddu16 => "iaddu16",
            Op::Isubu16 => "isubu16",
            Op::Imulu16 => "imulu16",
            Op::Vmad3 => "vmad3",
            Op::Vmad4 => "vmad4",
            Op::Vdp3 => "vdp3",
            Op::Vdp4 => "vdp4",
            Op::Vmul3 => "vmul3",
            Op::Vmul4 => "vmul4",
            Op::Vadd3 => "vadd3",
            Op::Vadd4 => "vadd4",
            Op::Vssq3 => "vssq3",
            Op::Vssq4 => "vssq4",
            Op::Vmov3 => "vmov3",
            Op::Vmov4 => "vmov4",
            Op::Fmad => "fmad",
            Op::Fadd => "fadd",
            Op::Fmul => "fmul",
            Op::Fsubflr => "fsubflr",
            Op::Frcp => "frcp",
            Op::Frsq => "frsq",
            Op::Fexp => "fexp",
            Op::Flog => "flog",
        }
    }

    /// The instruction named `name`.
    pub fn from_name(name: &str) -> Option<Op> {
        Op::ALL.iter().copied().find(|op| op.name() == name)
    }

    /// Its operands.
    pub const fn roles(self) -> &'static [Role] {
        use Role::*;
        match self {
            Op::Mov => &[Dest, Src],
            Op::Limm => &[Dest, Imm],
            Op::Vmad => &[Dest, VecSrc, VecSrc, VecSrc],
            Op::Vmul
            | Op::Vadd
            | Op::Vfrc
            | Op::Vdsx
            | Op::Vdsy
            | Op::Vmin
            | Op::Vmax
            | Op::Vdp => &[Dest, VecSrc, VecSrc],
            Op::Vrcp | Op::Vrsq | Op::Vlog | Op::Vexp => &[Dest, CompSrc],
            Op::Vmov => &[Dest, VecSrc],
            Op::Vmovc => &[Dest, Src, Src, Src, Swizzle],
            Op::Vmovcu8 => &[Dest, CompSrc, Src, Src, Swizzle],
            Op::Vpck(_, PackFormat::F32) => &[Dest, Src, Src, Swizzle],
            Op::Vpck(..) => &[Dest, Src, Swizzle],
            Op::Smp1d | Op::Smp2d | Op::Smp3d => &[Dest, Src, Src, Drc],
            Op::Smp1dbias
            | Op::Smp2dbias
            | Op::Smp3dbias
            | Op::Smp1dreplace
            | Op::Smp2dreplace
            | Op::Smp3dreplace
            | Op::Smp1dgrad
            | Op::Smp2dgrad
            | Op::Smp3dgrad => &[Dest, Src, Src, Src, Drc],
            Op::Wdf => &[Drc],
            Op::Phas | Op::Phasimm | Op::Emitstate | Op::Emitvertex => &[Imm, Imm],
            Op::Br | Op::Ba => &[Target],
            Op::And | Op::Or | Op::Xor | Op::Shl | Op::Shr | Op::Asr | Op::Rol => &[Dest, Src, Src],
            Op::Ima16 => &[Dest, Src, Src, Src],
            Op::Imae => &[Dest, HalfSrc, HalfSrc, HalfSrc],
            Op::Iadd16 | Op::Isub16 | Op::Imul16 | Op::Iaddu16 | Op::Isubu16 | Op::Imulu16 => {
                &[Dest, Src, Src]
            }
            Op::Vmad3 | Op::Vmad4 => &[Dest, VecSrc, VecSrc, VecSrc],
            Op::Vdp3 | Op::Vdp4 | Op::Vmul3 | Op::Vmul4 | Op::Vadd3 | Op::Vadd4 => &[Dest, VecSrc, VecSrc],
            Op::Vssq3 | Op::Vssq4 | Op::Vmov3 | Op::Vmov4 => &[Dest, VecSrc],
            Op::Fmad => &[Dest, CompSrc, CompSrc, CompSrc],
            Op::Fadd | Op::Fmul | Op::Fsubflr => &[Dest, CompSrc, CompSrc],
            Op::Frcp | Op::Frsq | Op::Fexp | Op::Flog => &[Dest, CompSrc],
        }
    }

    /// For an operation of a dual-issue pair, what the encoding needs of it.
    pub const fn dual(self) -> Option<DualOp> {
        // (first's index, second's, lanes, sources, vector sources, vector result, code, ext)
        let (first, second, lanes, sources, vector, result, code, ext) = match self {
            Op::Vmad3 => (0, None, 3, 3, true, true, 0, false),
            Op::Vdp3 => (1, Some(0), 3, 2, true, false, 1, false),
            Op::Vmul3 => (2, Some(1), 3, 2, true, true, 3, false),
            Op::Vadd3 => (3, Some(2), 3, 2, true, true, 4, false),
            Op::Vssq3 => (4, Some(3), 3, 1, true, false, 2, false),
            Op::Vmov3 => (5, Some(4), 3, 1, true, true, 5, false),
            Op::Vmad4 => (6, None, 4, 3, true, true, 0, false),
            Op::Vdp4 => (7, Some(0), 4, 2, true, false, 1, false),
            Op::Vmul4 => (8, Some(1), 4, 2, true, true, 3, false),
            Op::Vadd4 => (9, Some(2), 4, 2, true, true, 4, false),
            Op::Vssq4 => (10, Some(3), 4, 1, true, false, 2, false),
            Op::Vmov4 => (11, Some(4), 4, 1, true, true, 5, false),
            Op::Frsq => (12, Some(5), 0, 1, false, false, 6, false),
            Op::Frcp => (13, Some(6), 0, 1, false, false, 7, false),
            Op::Fmad => (14, Some(7), 0, 3, false, false, 0, true),
            Op::Fadd => (15, Some(8), 0, 2, false, false, 1, true),
            Op::Fmul => (16, Some(9), 0, 2, false, false, 2, true),
            Op::Fsubflr => (17, Some(10), 0, 2, false, false, 3, true),
            Op::Fexp => (18, Some(11), 0, 1, false, false, 4, true),
            Op::Flog => (19, Some(12), 0, 1, false, false, 5, true),
            _ => return None,
        };
        Some(DualOp { first, second, lanes, sources, vector, result, code, ext })
    }

    /// For a texture sample, its dimensions (1 to 3) and how it picks the level of detail.
    pub const fn sample(self) -> Option<(u32, SampleMode)> {
        use SampleMode::*;
        Some(match self {
            Op::Smp1d => (1, Auto),
            Op::Smp2d => (2, Auto),
            Op::Smp3d => (3, Auto),
            Op::Smp1dbias => (1, Bias),
            Op::Smp2dbias => (2, Bias),
            Op::Smp3dbias => (3, Bias),
            Op::Smp1dreplace => (1, Replace),
            Op::Smp2dreplace => (2, Replace),
            Op::Smp3dreplace => (3, Replace),
            Op::Smp1dgrad => (1, Gradient),
            Op::Smp2dgrad => (2, Gradient),
            Op::Smp3dgrad => (3, Gradient),
            _ => return None,
        })
    }

    /// The write mask when the text gives none: the two single-precision lanes of the vector
    /// instructions, one component for the complex ones, four lanes for a pack to bytes or C10,
    /// two for one to 16 bits or floats.
    pub const fn default_mask(self) -> u8 {
        match self {
            Op::Vmad
            | Op::Vmul
            | Op::Vadd
            | Op::Vfrc
            | Op::Vdsx
            | Op::Vdsy
            | Op::Vmin
            | Op::Vmax
            | Op::Vdp => 0b11,
            Op::Vrcp | Op::Vrsq | Op::Vlog | Op::Vexp => 0b01,
            Op::Vpck(PackFormat::U8 | PackFormat::S8 | PackFormat::O8 | PackFormat::C10, _) => 0b1111,
            // `.f32`'s is xy: see [`Inst::default_mask`].
            Op::Vmov | Op::Vmovc | Op::Vmovcu8 => 0b1111,
            Op::Vpck(..) => 0b11,
            _ => 0,
        }
    }
}

/// A pack's data format, as the encoding numbers them (the destination's at w1[8:6], the
/// source's at w1[11:9]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PackFormat {
    /// Unsigned bytes.
    U8,
    /// Signed bytes.
    S8,
    /// Offset bytes (a byte less 128).
    O8,
    /// Unsigned 16 bits.
    U16,
    /// Signed 16 bits.
    S16,
    /// Half precision.
    F16,
    /// Single precision.
    F32,
    /// Fixed point of 10 bits (the C10 colour format).
    C10,
}

impl PackFormat {
    /// Every (destination, source) pair there is an instruction for, in libusc's order.
    pub const PAIRS: [(PackFormat, PackFormat); 54] = [
        (PackFormat::U8, PackFormat::U8),
        (PackFormat::U8, PackFormat::S8),
        (PackFormat::U8, PackFormat::O8),
        (PackFormat::U8, PackFormat::U16),
        (PackFormat::U8, PackFormat::S16),
        (PackFormat::U8, PackFormat::F16),
        (PackFormat::U8, PackFormat::F32),
        (PackFormat::S8, PackFormat::U8),
        (PackFormat::S8, PackFormat::S8),
        (PackFormat::S8, PackFormat::O8),
        (PackFormat::S8, PackFormat::U16),
        (PackFormat::S8, PackFormat::S16),
        (PackFormat::S8, PackFormat::F16),
        (PackFormat::S8, PackFormat::F32),
        (PackFormat::O8, PackFormat::U8),
        (PackFormat::O8, PackFormat::S8),
        (PackFormat::O8, PackFormat::O8),
        (PackFormat::O8, PackFormat::U16),
        (PackFormat::O8, PackFormat::S16),
        (PackFormat::O8, PackFormat::F16),
        (PackFormat::O8, PackFormat::F32),
        (PackFormat::U16, PackFormat::U8),
        (PackFormat::U16, PackFormat::S8),
        (PackFormat::U16, PackFormat::O8),
        (PackFormat::U16, PackFormat::U16),
        (PackFormat::U16, PackFormat::S16),
        (PackFormat::U16, PackFormat::F16),
        (PackFormat::U16, PackFormat::F32),
        (PackFormat::S16, PackFormat::U8),
        (PackFormat::S16, PackFormat::S8),
        (PackFormat::S16, PackFormat::O8),
        (PackFormat::S16, PackFormat::U16),
        (PackFormat::S16, PackFormat::S16),
        (PackFormat::S16, PackFormat::F16),
        (PackFormat::S16, PackFormat::F32),
        (PackFormat::F16, PackFormat::U8),
        (PackFormat::F16, PackFormat::S8),
        (PackFormat::F16, PackFormat::O8),
        (PackFormat::F16, PackFormat::U16),
        (PackFormat::F16, PackFormat::S16),
        (PackFormat::F16, PackFormat::F16),
        (PackFormat::F16, PackFormat::F32),
        (PackFormat::F16, PackFormat::C10),
        (PackFormat::F32, PackFormat::U8),
        (PackFormat::F32, PackFormat::S8),
        (PackFormat::F32, PackFormat::O8),
        (PackFormat::F32, PackFormat::U16),
        (PackFormat::F32, PackFormat::S16),
        (PackFormat::F32, PackFormat::F16),
        (PackFormat::F32, PackFormat::F32),
        (PackFormat::F32, PackFormat::C10),
        (PackFormat::C10, PackFormat::F16),
        (PackFormat::C10, PackFormat::F32),
        (PackFormat::C10, PackFormat::C10),
    ];

    /// The encoding's number.
    pub const fn code(self) -> u32 {
        self as u32
    }

    /// F16 or F32.
    pub const fn is_float(self) -> bool {
        matches!(self, PackFormat::F16 | PackFormat::F32)
    }
}

/// `vpck<d><s>`, by destination and source format ("" where there is none).
const VPCK_NAMES: [[&str; 8]; 8] = [
    ["vpcku8u8", "vpcku8s8", "vpcku8o8", "vpcku8u16", "vpcku8s16", "vpcku8f16", "vpcku8f32", ""],
    ["vpcks8u8", "vpcks8s8", "vpcks8o8", "vpcks8u16", "vpcks8s16", "vpcks8f16", "vpcks8f32", ""],
    ["vpcko8u8", "vpcko8s8", "vpcko8o8", "vpcko8u16", "vpcko8s16", "vpcko8f16", "vpcko8f32", ""],
    ["vpcku16u8", "vpcku16s8", "vpcku16o8", "vpcku16u16", "vpcku16s16", "vpcku16f16", "vpcku16f32", ""],
    ["vpcks16u8", "vpcks16s8", "vpcks16o8", "vpcks16u16", "vpcks16s16", "vpcks16f16", "vpcks16f32", ""],
    ["vpckf16u8", "vpckf16s8", "vpckf16o8", "vpckf16u16", "vpckf16s16", "vpckf16f16", "vpckf16f32", "vpckf16c10"],
    ["vpckf32u8", "vpckf32s8", "vpckf32o8", "vpckf32u16", "vpckf32s16", "vpckf32f16", "vpckf32f32", "vpckf32c10"],
    ["", "", "", "", "", "vpckc10f16", "vpckc10f32", "vpckc10c10"],
];

/// An operation of a dual-issue pair as `libusc`'s tables describe it (`g_asDiVecOp1Desc`,
/// `g_asDiVecOp2Desc`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DualOp {
    /// Its row as the pair's first operation (`DIVEC_OP1_*`).
    pub first: usize,
    /// Its column as the second (`DIVEC_OP2_*`), if it can be one (`vmad` cannot).
    pub second: Option<usize>,
    /// 3 or 4 for the vector operations, 0 for the scalar ones.
    pub lanes: u8,
    /// Its sources, 1 to 3.
    pub sources: usize,
    /// Whether its sources are vectors (with swizzles), else single floats (a component).
    pub vector: bool,
    /// Whether its result is a vector.
    pub result: bool,
    /// The operation's code (the first's at w1[14:12], the second's at w0[20:18]).
    pub code: u32,
    /// And its extension bit (the first's w1[22], the second's w1[11]).
    pub ext: bool,
}

/// The second operation of a dual-issue pair: its operation and operands (the destination
/// first). It has no modifiers or predicate of its own: the pair's are the first's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Second {
    pub op: Op,
    pub args: [Operand; 4],
}

impl Second {
    /// The operands in use.
    pub fn operands(&self) -> &[Operand] {
        &self.args[..self.op.roles().len()]
    }
}

/// How a texture sample picks its level of detail (its mip-map level).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SampleMode {
    /// From the coordinates' derivatives, as the hardware finds them.
    Auto,
    /// That, plus a bias from a register.
    Bias,
    /// The level from a register.
    Replace,
    /// From derivatives given in registers.
    Gradient,
}

/// A source's data format, where an instruction takes one (`pa2.f16`): the texture
/// coordinates of a sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Single-precision floats, the default.
    F32,
    /// Half-precision floats.
    F16,
    /// 10-bit fixed point (`c10`).
    C10,
    /// `ima16`'s b and c: one byte of each 16-bit lane, unsigned (`.u8`; a register's byte
    /// `.lo` or `.hi`).
    U8,
    /// The same, signed (`.s8`).
    S8,
    /// The same, libusc's "offset" byte (`.o8`).
    O8,
}

impl Format {
    /// `ima16`'s byte formats, in their code order (1, 2, 3; 0 is 16 bits).
    pub const BYTES: [Format; 3] = [Format::U8, Format::S8, Format::O8];

    /// The suffix in the text (`f32`, the default, has none).
    pub const fn name(self) -> &'static str {
        match self {
            Format::F32 => "",
            Format::F16 => "f16",
            Format::C10 => "c10",
            Format::U8 => "u8",
            Format::S8 => "s8",
            Format::O8 => "o8",
        }
    }
}

/// A register bank, or what else an operand is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bank {
    /// r*n*: the program's temporaries.
    Temp,
    /// o*n*: the outputs (a vertex program's vertex, a pixel program's colour).
    Output,
    /// pa*n*: the primary attributes (per instance: the vertex, the iterated values).
    Primary,
    /// sa*n*: the secondary attributes (per program: constants, texture state).
    Secondary,
    /// c*n*: the floating-point constants of the hardware.
    Const,
    /// #*n*: an immediate.
    Imm,
    /// drc*n*: a data-return counter.
    Drc,
    /// A bare swizzle (its code in `num`).
    Swizzle,
    /// p*n*: a predicate register, written by a test.
    Pred,
    /// `_`: a test's result not written back, only its predicate.
    Discard,
    /// i*n*: the internal registers (i0..i2), a dual-issue pair's.
    Internal,
}

impl Bank {
    /// The register prefix in the text.
    pub const fn prefix(self) -> &'static str {
        match self {
            Bank::Temp => "r",
            Bank::Output => "o",
            Bank::Primary => "pa",
            Bank::Secondary => "sa",
            Bank::Const => "c",
            Bank::Imm => "#",
            Bank::Drc => "drc",
            Bank::Swizzle => "",
            Bank::Pred => "p",
            Bank::Discard => "_",
            Bank::Internal => "i",
        }
    }
}

/// A four-component swizzle: for each lane (x first), the component read, three bits each
/// as `libusc` keeps them: 0 x, 1 y, 2 z, 3 w, 4 the constant 0, 5 1, 6 2, 7 ½.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Swizzle(pub u16);

impl Swizzle {
    /// Each lane its own component.
    pub const XYZW: Swizzle = Swizzle::new([0, 1, 2, 3]);
    /// Every lane x.
    pub const XXXX: Swizzle = Swizzle::new([0, 0, 0, 0]);
    /// Every lane y.
    pub const YYYY: Swizzle = Swizzle::new([1, 1, 1, 1]);
    /// Every lane z.
    pub const ZZZZ: Swizzle = Swizzle::new([2, 2, 2, 2]);
    /// Every lane w.
    pub const WWWW: Swizzle = Swizzle::new([3, 3, 3, 3]);

    /// The letters, in lane order.
    pub const CHARS: [u8; 8] = *b"xyzw012h";

    /// From the four selects.
    pub const fn new(s: [u8; 4]) -> Swizzle {
        Swizzle(
            (s[0] as u16 & 7)
                | (s[1] as u16 & 7) << 3
                | (s[2] as u16 & 7) << 6
                | (s[3] as u16 & 7) << 9,
        )
    }

    /// Lane `i`'s select.
    pub const fn lane(self, i: usize) -> u8 {
        (self.0 >> (3 * i) & 7) as u8
    }

    /// From four letters of [`Swizzle::CHARS`].
    pub fn parse(s: &str) -> Option<Swizzle> {
        let b = s.as_bytes();
        if b.len() != 4 {
            return None;
        }
        let mut sel = [0u8; 4];
        for (i, c) in b.iter().enumerate() {
            sel[i] = Swizzle::CHARS.iter().position(|x| x == c)? as u8;
        }
        Some(Swizzle::new(sel))
    }
}

/// A test's condition on the instruction's result, as `libusc` builds its `setp`
/// comparisons: a test of the sign and one of zero, combined. `vadd` with `-b` subtracts, so
/// `vadd.tlt _, p0, r0, -r2` sets p0 where r0 < r2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cond {
    /// `.tgt`: positive and not zero.
    Gt,
    /// `.tge`: positive or zero.
    Ge,
    /// `.teq`: zero.
    Eq,
    /// `.tlt`: negative and not zero.
    Lt,
    /// `.tle`: negative or zero.
    Le,
    /// `.tne`: not zero.
    Ne,
}

impl Cond {
    pub const ALL: [Cond; 6] = [Cond::Gt, Cond::Ge, Cond::Eq, Cond::Lt, Cond::Le, Cond::Ne];

    /// The modifier.
    pub const fn name(self) -> &'static str {
        match self {
            Cond::Gt => "tgt",
            Cond::Ge => "tge",
            Cond::Eq => "teq",
            Cond::Lt => "tlt",
            Cond::Le => "tle",
            Cond::Ne => "tne",
        }
    }

    /// (`USEASM_TEST_SIGN_*`, `USEASM_TEST_ZERO_*`, combined with and): sign 0 any, 1
    /// negative, 2 positive; zero 0 any, 1 zero, 2 not zero. libusc's `SETP*` use these.
    pub const fn parts(self) -> (u32, u32, bool) {
        match self {
            Cond::Gt => (2, 2, true),
            Cond::Ge => (2, 1, false),
            Cond::Eq => (0, 1, true),
            Cond::Lt => (1, 2, true),
            Cond::Le => (1, 1, false),
            Cond::Ne => (0, 2, true),
        }
    }
}

/// Which of the result's channels a test looks at (`USEASM_TEST_CHANSEL_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chan {
    /// Channel 0, the default (no modifier).
    C0,
    /// `.c1`.
    C1,
    /// `.c2`.
    C2,
    /// `.c3`.
    C3,
    /// `.andall`: all of them.
    AndAll,
    /// `.orall`: any of them.
    OrAll,
    /// `.perchan`: each channel to its own predicate (the destination must be p0).
    PerChan,
}

impl Chan {
    pub const ALL: [Chan; 7] = [
        Chan::C0,
        Chan::C1,
        Chan::C2,
        Chan::C3,
        Chan::AndAll,
        Chan::OrAll,
        Chan::PerChan,
    ];

    /// The modifier ("" for channel 0).
    pub const fn name(self) -> &'static str {
        match self {
            Chan::C0 => "",
            Chan::C1 => "c1",
            Chan::C2 => "c2",
            Chan::C3 => "c3",
            Chan::AndAll => "andall",
            Chan::OrAll => "orall",
            Chan::PerChan => "perchan",
        }
    }

    /// `USEASM_TEST_CHANSEL_*`.
    pub const fn useasm(self) -> u32 {
        match self {
            Chan::C0 => 0,
            Chan::C1 => 1,
            Chan::C2 => 2,
            Chan::C3 => 3,
            Chan::AndAll => 4,
            Chan::OrAll => 5,
            Chan::PerChan => 8,
        }
    }
}

/// An instruction's test: it also writes a predicate, from a condition on its result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Test {
    pub cond: Cond,
    pub chan: Chan,
}

/// An instruction's predicate: it runs only where the predicate register holds (or, with
/// `!`, does not).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pred {
    /// Always.
    None,
    /// `p0`.
    P0,
    /// `p1`.
    P1,
    /// `!p0`.
    NotP0,
    /// `!p1`.
    NotP1,
    /// `p2`.
    P2,
    /// `p3`.
    P3,
    /// `pn`: the per-instance predicate.
    Pn,
    /// `!p2`.
    NotP2,
}

impl Pred {
    /// All of them, in `libusc`'s order (`USEASM_PRED_*`).
    pub const ALL: [Pred; 9] = [
        Pred::None,
        Pred::P0,
        Pred::P1,
        Pred::NotP0,
        Pred::NotP1,
        Pred::P2,
        Pred::P3,
        Pred::Pn,
        Pred::NotP2,
    ];

    /// Its text ("" for none).
    pub const fn name(self) -> &'static str {
        match self {
            Pred::None => "",
            Pred::P0 => "p0",
            Pred::P1 => "p1",
            Pred::NotP0 => "!p0",
            Pred::NotP1 => "!p1",
            Pred::P2 => "p2",
            Pred::P3 => "p3",
            Pred::Pn => "pn",
            Pred::NotP2 => "!p2",
        }
    }

    /// `USEASM_PRED_*`.
    pub const fn useasm(self) -> u32 {
        self as u32
    }
}

/// Instruction modifiers, the `.name` suffixes of the mnemonic.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mods(pub u32);

impl Mods {
    /// `.skipinv`: instances that are only padding do nothing.
    pub const SKIPINV: Mods = Mods(1 << 0);
    /// `.f2`: `libusc`'s flags-1 bit 2, meaning unknown (once taken for the end, which on
    /// this core it is not: measured, a pixel program that ends with it never ends).
    pub const F2: Mods = Mods(1 << 1);
    /// `.nosched`: no task switch after it.
    pub const NOSCHED: Mods = Mods(1 << 2);
    /// `.end`: the program ends after this instruction (`libusc`'s flags-1 bit 17; the bit
    /// `libGLESv2` sets on a program's last instruction, measured on the GPU).
    pub const END: Mods = Mods(1 << 3);
    /// `.scale` (`vpck`): 0.0..1.0 to the integer range.
    pub const SCALE: Mods = Mods(1 << 4);
    /// `.f32` (`smp`): the sample returned as single-precision floats.
    pub const F32: Mods = Mods(1 << 5);
    /// `.f16` (`smp`): as half-precision floats.
    pub const F16: Mods = Mods(1 << 6);
    /// `.data` (`smp`): the raw texel data (with `.info`, both).
    pub const DATA: Mods = Mods(1 << 7);
    /// `.info` (`smp`): the sample's information instead.
    pub const INFO: Mods = Mods(1 << 8);
    /// `.minpack` (`smp`).
    pub const MINPACK: Mods = Mods(1 << 9);
    /// `.freep` (`emit`): frees the partition.
    pub const FREEP: Mods = Mods(1 << 10);
    /// `.allinst` (a branch): `USEASM_OPFLAGS3_ALLINSTANCES`.
    pub const ALLINST: Mods = Mods(1 << 11);
    /// `.anyinst` (a branch): `USEASM_OPFLAGS3_ANYINSTANCES`.
    pub const ANYINST: Mods = Mods(1 << 12);
    /// `.signed` (`ima16`, `imae`): `USEASM_OPFLAGS2` 0x1000, w1[11].
    pub const SIGNED: Mods = Mods(1 << 13);
    /// `.s16` (`imae`): c a signed half (zero-extended without).
    pub const S16: Mods = Mods(1 << 14);
    /// `.u32` (`imae`): c all 32 bits.
    pub const U32: Mods = Mods(1 << 15);
    /// `.sample` (`phasimm`): the next phase at the sample rate.
    pub const SAMPLE: Mods = Mods(1 << 16);
    /// `.selective` (`phasimm`): at the selective rate.
    pub const SELECTIVE: Mods = Mods(1 << 17);
    /// `.waitpt` (`phasimm`): it waits for the punch-through (`USEASM_INTSRCSEL_PT`).
    pub const WAITPT: Mods = Mods(1 << 18);
    /// `.waitvcull` (`phasimm`): for the vertex culling.
    pub const WAITVCULL: Mods = Mods(1 << 19);
    /// `.waitend` (`phasimm`): for the end.
    pub const WAITEND: Mods = Mods(1 << 20);
    /// `.perinst` (`phasimm`): the instances one at a time, not in parallel.
    pub const PERINST: Mods = Mods(1 << 21);
    /// `.u8` (`vmov`): four bytes. (`.f16`, `.f32` are the samples' result formats too.)
    pub const U8: Mods = Mods(1 << 22);
    /// `.i16` (`vmov`): two 16-bit integers.
    pub const I16: Mods = Mods(1 << 23);
    /// `.i32` (`vmov`): 32-bit integers.
    pub const I32: Mods = Mods(1 << 24);
    /// `.c10` (`vmov`): four 10-bit lanes in a pair.
    pub const C10: Mods = Mods(1 << 25);
    /// `.cin` (`imae`): adds the carry register's carry (libusc's `CIENABLE`, w1[9]).
    pub const CIN: Mods = Mods(1 << 26);
    /// `.cout` (`imae`): writes the carry out to the carry register (`COUTENABLE`, w1[8]).
    pub const COUT: Mods = Mods(1 << 27);
    /// `.i1` (`imae` with a carry): the carry register i1 rather than i0 (w1[15]).
    pub const I1: Mods = Mods(1 << 28);

    /// Each with its name, in printing order.
    pub const NAMES: [(Mods, &'static str); 29] = [
        (Mods::SKIPINV, "skipinv"),
        (Mods::NOSCHED, "nosched"),
        (Mods::F2, "f2"),
        (Mods::SCALE, "scale"),
        (Mods::F32, "f32"),
        (Mods::F16, "f16"),
        (Mods::DATA, "data"),
        (Mods::INFO, "info"),
        (Mods::MINPACK, "minpack"),
        (Mods::FREEP, "freep"),
        (Mods::ALLINST, "allinst"),
        (Mods::ANYINST, "anyinst"),
        (Mods::SIGNED, "signed"),
        (Mods::S16, "s16"),
        (Mods::U32, "u32"),
        (Mods::SAMPLE, "sample"),
        (Mods::SELECTIVE, "selective"),
        (Mods::WAITPT, "waitpt"),
        (Mods::WAITVCULL, "waitvcull"),
        (Mods::WAITEND, "waitend"),
        (Mods::PERINST, "perinst"),
        (Mods::U8, "u8"),
        (Mods::I16, "i16"),
        (Mods::I32, "i32"),
        (Mods::C10, "c10"),
        (Mods::CIN, "cin"),
        (Mods::COUT, "cout"),
        (Mods::I1, "i1"),
        (Mods::END, "end"),
    ];

    pub const fn has(self, m: Mods) -> bool {
        self.0 & m.0 != 0
    }

    pub const fn with(self, m: Mods) -> Mods {
        Mods(self.0 | m.0)
    }
}

/// One operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Operand {
    pub bank: Bank,
    /// The register number, the immediate value, the counter or the swizzle's code.
    pub num: u32,
    /// `-r0`.
    pub neg: bool,
    /// `|r0|`.
    pub abs: bool,
    /// `~r0`, `~#5`: the bitwise complement (a bitwise instruction's second source).
    pub inv: bool,
    /// A vector source's swizzle (`r0.xxyy`; identity when none is written).
    pub swizzle: Swizzle,
    /// A component source's component (`r0.y`): 0 x .. 3 w.
    pub comp: u8,
    /// A destination's write mask (`r8.xy`): bit 0 x .. 3 w.
    pub mask: u8,
    /// A source's data format (`pa2.f16`).
    pub format: Format,
    /// A 16-bit half (`r0.lo`, `r0.hi`; `imae`'s sources).
    pub half: Half,
}

/// [`Operand::half`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Half {
    /// The whole register (no suffix).
    Whole,
    /// Bits 15..0 (`.lo`).
    Lo,
    /// Bits 31..16 (`.hi`).
    Hi,
}

impl Operand {
    /// A plain register or value.
    pub const fn new(bank: Bank, num: u32) -> Operand {
        Operand {
            bank,
            num,
            neg: false,
            abs: false,
            inv: false,
            half: Half::Whole,
            swizzle: Swizzle::XYZW,
            comp: 0,
            mask: 0,
            format: Format::F32,
        }
    }

    pub const fn r(n: u32) -> Operand {
        Operand::new(Bank::Temp, n)
    }

    pub const fn o(n: u32) -> Operand {
        Operand::new(Bank::Output, n)
    }

    pub const fn pa(n: u32) -> Operand {
        Operand::new(Bank::Primary, n)
    }

    pub const fn sa(n: u32) -> Operand {
        Operand::new(Bank::Secondary, n)
    }

    pub const fn imm(v: u32) -> Operand {
        Operand::new(Bank::Imm, v)
    }

    /// p*n*, a test's predicate.
    pub const fn p(n: u32) -> Operand {
        Operand::new(Bank::Pred, n)
    }

    /// `_`: a test's result not written.
    pub const fn discard() -> Operand {
        Operand::new(Bank::Discard, 0)
    }

    pub const fn neg(mut self) -> Operand {
        self.neg = !self.neg;
        self
    }

    pub const fn abs(mut self) -> Operand {
        self.abs = true;
        self
    }

    pub const fn half(mut self, half: Half) -> Operand {
        self.half = half;
        self
    }

    pub const fn inv(mut self) -> Operand {
        self.inv = !self.inv;
        self
    }

    pub const fn swz(mut self, s: Swizzle) -> Operand {
        self.swizzle = s;
        self
    }

    pub const fn mask(mut self, m: u8) -> Operand {
        self.mask = m;
        self
    }

    pub const fn format(mut self, f: Format) -> Operand {
        self.format = f;
        self
    }

    pub const fn comp(mut self, c: u8) -> Operand {
        self.comp = c;
        self
    }
}

/// One instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Inst {
    pub op: Op,
    pub pred: Pred,
    pub mods: Mods,
    /// The repeat count (`.rpt4`: the instruction runs on four registers in turn); 0 none.
    pub repeat: u8,
    /// A test: the operands are then the destination, the predicate written, the sources.
    pub test: Option<Test>,
    pub args: [Operand; MAX_ARGS],
    /// A dual-issue pair's second operation (this one, the first, an operation of
    /// [`Op::dual`] too): both in one instruction.
    pub second: Option<Second>,
}

impl Inst {
    /// `op` with `args` (as many as it takes) and no modifiers; a destination without a mask
    /// gets the instruction's default one.
    pub fn new(op: Op, args: &[Operand]) -> Inst {
        let mut a = [Operand::imm(0); MAX_ARGS];
        a[..args.len()].copy_from_slice(args);
        if op.roles().first() == Some(&Role::Dest) && a[0].mask == 0 {
            a[0].mask = op.default_mask();
        }
        Inst {
            op,
            pred: Pred::None,
            mods: Mods(0),
            repeat: 0,
            test: None,
            args: a,
            second: None,
        }
    }

    /// `op` with a test: `args` are the destination ([`Operand::discard`] for none), the
    /// predicate written and the sources; the destination's default mask is x.
    pub fn new_test(op: Op, test: Test, args: &[Operand]) -> Inst {
        let mut i = Inst::new(op, &[]);
        i.test = Some(test);
        i.args[..args.len()].copy_from_slice(args);
        if i.args[0].mask == 0 {
            i.args[0].mask = 1;
        }
        i
    }

    /// Its operands' roles: the instruction's, and with a test, the predicate written after
    /// the destination.
    pub fn roles(&self) -> &'static [Role] {
        use Role::*;
        match (self.test, self.op.roles()) {
            (Some(_), [Dest, VecSrc, VecSrc]) => &[Dest, PredDest, VecSrc, VecSrc],
            (Some(_), [Dest, CompSrc]) => &[Dest, PredDest, CompSrc],
            (_, r) => r,
        }
    }

    /// The destination's write mask when the text gives none: a test writes x, `vmov.f32`
    /// its pair's two lanes (and `vmovc.f32`, whose test writes no predicate).
    pub fn default_mask(&self) -> u8 {
        let vmov = matches!(self.op, Op::Vmov | Op::Vmovc | Op::Vmovcu8);
        if vmov && self.mods.has(Mods::F32) {
            0b11
        } else if vmov {
            0b1111
        } else if self.test.is_some() {
            1
        } else {
            self.op.default_mask()
        }
    }

    pub fn with(mut self, m: Mods) -> Inst {
        self.mods = self.mods.with(m);
        self
    }

    pub fn pred(mut self, p: Pred) -> Inst {
        self.pred = p;
        self
    }

    pub fn rpt(mut self, n: u8) -> Inst {
        self.repeat = n;
        self
    }

    /// The operands in use.
    pub fn operands(&self) -> &[Operand] {
        &self.args[..self.roles().len()]
    }
}
