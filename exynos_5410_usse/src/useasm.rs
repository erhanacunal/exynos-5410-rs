//! An instruction as `libusc`'s assembler takes it: the `USE_INST` its
//! `UseAssembleInstruction` encodes (the layout and the enumerations are in `libusc`'s DWARF;
//! the flag bits, which are preprocessor definitions there, were found by probing it). The
//! differential tester (`tools/usse`) sends this to the stock assembler and compares the
//! words with [`encode`](crate::encode)'s.

use crate::isa::{Bank, Format, Half, Inst, Mods, Op, Operand, Role};

/// `USE_INST` in short: the opcode, the three flag words, the test word and the arguments
/// (number, type, flags, index each).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UseInst {
    pub op: u32,
    pub flags1: u32,
    pub flags2: u32,
    pub flags3: u32,
    pub test: u32,
    pub args: [[u32; 4]; 11],
    pub nargs: usize,
    /// A branch's target: relative to the branch for `br`, absolute for `ba` (the oracle
    /// gives libusc label 0 there).
    pub label: Option<u32>,
    /// A dual-issue pair's second operation, the first's `psNext` ([`flags1::DUAL`] set).
    pub second: Option<UseSecond>,
}

/// The second `USE_INST` of a dual-issue pair: its opcode, flags 1 (the write mask alone) and
/// arguments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UseSecond {
    pub op: u32,
    pub flags1: u32,
    pub args: [[u32; 4]; 11],
    pub nargs: usize,
}

/// `USEASM_OPFLAGS1_*`.
pub mod flags1 {
    pub const SKIPINVALID: u32 = 1 << 0;
    /// Meaning unknown (`.f2`).
    pub const BIT2: u32 = 1 << 2;
    pub const NOSCHED: u32 = 1 << 3;
    /// The repeat count, 0..16 (0 and 1 the same but for `smp`).
    pub const REPEAT_SHIFT: u32 = 4;
    /// The write mask.
    pub const MASK_SHIFT: u32 = 9;
    /// `USEASM_PRED_*`.
    pub const PRED_SHIFT: u32 = 13;
    /// The end of the program (`.end`).
    pub const END: u32 = 1 << 17;
    /// A dual-issue pair: the second operation is `psNext`.
    pub const DUAL: u32 = 1 << 25;
    /// The pair's unified store registers hold F16 (w1[21]).
    pub const F16: u32 = 1 << 26;
    /// `vmov.u8` (libusc's `IMOVC_U8`).
    pub const U8: u32 = 1 << 1;
    /// A test: the instruction also writes a predicate (`USE_INST`'s `uTest` says how).
    pub const TEST: u32 = 1 << 30;
}

/// `USE_INST`'s `uTest`: the sign test (`USEASM_TEST_SIGN_*`) in bits 0–1, the zero test
/// (`USEASM_TEST_ZERO_*`) in 2–3, `USEASM_TEST_CRCOMB_AND` bit 4, the channel select
/// (`USEASM_TEST_CHANSEL_*`) in 5–8, the mask type (`USEASM_TEST_MASK_*`) in 9–11.
pub mod test {
    pub const ZERO_SHIFT: u32 = 2;
    pub const AND: u32 = 1 << 4;
    pub const CHANSEL_SHIFT: u32 = 5;
}

/// `USEASM_OPFLAGS2_*`.
pub mod flags2 {
    /// `vpck`'s scale to the integer range.
    pub const SCALE: u32 = 1 << 8;
    /// `ima16`, `imae`: signed (w1[11]).
    pub const SIGNED: u32 = 1 << 12;
    /// `vmov`'s formats (libusc's `IMOVC_I16`, `_I32`, `IMOVC`, `IMOVC_C10`).
    pub const I16: u32 = 0x8_0000;
    pub const I32: u32 = 0x10_0000;
    pub const F32: u32 = 0x20_0000;
    pub const C10: u32 = 0x80_0000;
}

/// `USEASM_OPFLAGS3_*` (these are in the DWARF).
pub mod flags3 {
    pub const SAMPLEDATA: u32 = 4;
    pub const SAMPLEINFO: u32 = 8;
    pub const SAMPLEDATAANDINFO: u32 = 0x8000;
    pub const MINPACK: u32 = 0x1_0000;
    pub const FREEP: u32 = 0x10_0000;
    pub const ALLINSTANCES: u32 = 0x40_0000;
    pub const ANYINSTANCES: u32 = 0x80_0000;
    /// A dual-issue pair's source configuration (which slots its sources take), bits 24–25.
    pub const SRCCFG_SHIFT: u32 = 24;
    /// A dual-issue pair of three-lane operations.
    pub const VEC3: u32 = 0x400_0000;
}

/// `USEASM_ARGFLAGS_*`.
pub mod argflags {
    pub const NEGATE: u32 = 1 << 0;
    pub const ABSOLUTE: u32 = 1 << 1;
    /// The component a complex instruction reads.
    pub const COMP_SHIFT: u32 = 5;
    /// The bitwise complement (a bitwise instruction's second source).
    pub const INVERT: u32 = 1 << 11;
    /// A 16-bit half (`imae`'s sources).
    pub const LOW: u32 = 1 << 12;
    pub const HIGH: u32 = 1 << 13;
    /// A destination not written back (a test's).
    pub const DISABLEWB: u32 = 1 << 16;
    /// The source's format (inferred names: F16, C10; a sample's coordinates).
    pub const FMTF16: u32 = 1 << 22;
    pub const FMTC10: u32 = 1 << 24;
}

/// `USEASM_REGTYPE_*`.
pub mod regtype {
    pub const TEMP: u32 = 0;
    pub const OUTPUT: u32 = 1;
    pub const PRIMATTR: u32 = 2;
    pub const SECATTR: u32 = 3;
    pub const FPCONSTANT: u32 = 6;
    pub const IMMEDIATE: u32 = 8;
    pub const DRC: u32 = 0xA;
    pub const LABEL: u32 = 0xB;
    pub const PREDICATE: u32 = 0xC;
    pub const SWIZZLE: u32 = 0xF;
    pub const FPINTERNAL: u32 = 7;
    pub const INTSRCSEL: u32 = 0x10;
    /// `phasimm`'s wait with number 0: none.
    pub const ADDRESSMODE: u32 = 0xE;
}

/// `USEASM_INTSRCSEL_*` a sample's result format takes.
pub mod intsrcsel {
    pub const NONE: u32 = 0x15;
    pub const F32: u32 = 0x4E;
    pub const F16: u32 = 0x4F;
    /// `imae`'s third source: a half zero- or sign-extended, or 32 bits.
    pub const Z16: u32 = 0x27;
    pub const S16: u32 = 0x28;
    pub const U32: u32 = 0x29;
    /// `ima16`'s second and third sources: 16 bits.
    pub const U16: u32 = 0x2C;
    /// `ima16`'s byte formats.
    pub const U8: u32 = 0x1E;
    pub const S8: u32 = 0x1F;
    pub const O8: u32 = 0x20;
    /// `imae`'s carry in and out (`CIENABLE`, `COUTENABLE`).
    pub const CIN: u32 = 0x2A;
    pub const COUT: u32 = 0x2B;
}

impl Op {
    /// `USEASM_OP_*`.
    pub const fn useasm(self) -> u32 {
        match self {
            Op::Mov => 163,
            Op::Limm => 155,
            Op::Vmad => 278,
            Op::Vmul => 279,
            Op::Vadd => 280,
            Op::Vfrc => 281,
            Op::Vmin => 282,
            Op::Vmax => 283,
            Op::Vdsx => 284,
            Op::Vdsy => 285,
            Op::Vdp => 286,
            Op::Vrcp => 298,
            Op::Vrsq => 299,
            Op::Vlog => 300,
            Op::Vexp => 301,
            Op::Vmov => 275,
            Op::Vmovc => 276,
            Op::Vmovcu8 => 277,
            Op::Vpck(d, s) => {
                // VPCKU8U8 302 on: the 8- and 16-bit destinations seven sources each (U8 to
                // F32), F16 and F32 eight (C10 too), C10 three (F16, F32, C10).
                use crate::isa::PackFormat::*;
                match (d, s) {
                    (C10, F16) => 353,
                    (C10, F32) => 354,
                    (C10, _) => 355,
                    (F32, _) => 345 + s.code(),
                    (F16, _) => 337 + s.code(),
                    _ => 302 + 7 * d.code() + s.code(),
                }
            }
            Op::Smp1d => 111,
            Op::Smp2d => 112,
            Op::Smp3d => 113,
            Op::Smp1dbias => 114,
            Op::Smp2dbias => 115,
            Op::Smp3dbias => 116,
            Op::Smp1dreplace => 117,
            Op::Smp2dreplace => 118,
            Op::Smp3dreplace => 119,
            Op::Smp1dgrad => 120,
            Op::Smp2dgrad => 121,
            Op::Smp3dgrad => 122,
            Op::Wdf => 154,
            Op::Phas => 216,
            Op::Phasimm => 217,
            Op::Emitstate => 159,
            Op::Emitvertex => 160,
            Op::Br => 150,
            Op::Ba => 149,
            Op::And => 79,
            Op::Or => 80,
            Op::Xor => 81,
            Op::Shl => 82,
            Op::Shr => 83,
            Op::Asr => 84,
            Op::Rol => 85,
            Op::Ima16 => 99,
            Op::Imae => 100,
            Op::Iadd16 => 228,
            Op::Isub16 => 229,
            Op::Imul16 => 230,
            Op::Iaddu16 => 231,
            Op::Isubu16 => 232,
            Op::Imulu16 => 233,
            Op::Vmad3 => 263,
            Op::Vmad4 => 264,
            Op::Vdp3 => 261,
            Op::Vdp4 => 262,
            Op::Vmul3 => 265,
            Op::Vmul4 => 266,
            Op::Vadd3 => 267,
            Op::Vadd4 => 268,
            Op::Vssq3 => 271,
            Op::Vssq4 => 272,
            Op::Vmov3 => 273,
            Op::Vmov4 => 274,
            Op::Fmad => 0,
            Op::Fadd => 166,
            Op::Fmul => 165,
            Op::Fsubflr => 207,
            Op::Frcp => 4,
            Op::Frsq => 5,
            Op::Fexp => 7,
            Op::Flog => 6,
        }
    }
}

fn reg(o: &Operand) -> [u32; 4] {
    let t = match o.bank {
        Bank::Temp => regtype::TEMP,
        Bank::Output => regtype::OUTPUT,
        Bank::Primary => regtype::PRIMATTR,
        Bank::Secondary => regtype::SECATTR,
        Bank::Const => regtype::FPCONSTANT,
        Bank::Imm => regtype::IMMEDIATE,
        Bank::Drc => regtype::DRC,
        Bank::Swizzle => regtype::SWIZZLE,
        Bank::Pred => regtype::PREDICATE,
        Bank::Discard => return [0, regtype::TEMP, argflags::DISABLEWB, 0],
        Bank::Internal => regtype::FPINTERNAL,
    };
    let fmt = match o.format {
        Format::F32 => 0,
        Format::F16 => argflags::FMTF16,
        Format::C10 => argflags::FMTC10,
        // ima16's bytes: its own arguments (below); the byte by .lo/.hi.
        Format::U8 | Format::S8 | Format::O8 => 0,
    };
    let f = (o.neg as u32) * argflags::NEGATE
        | (o.abs as u32) * argflags::ABSOLUTE
        | (o.inv as u32) * argflags::INVERT
        | (o.comp as u32) << argflags::COMP_SHIFT
        | match o.half {
            Half::Whole => 0,
            Half::Lo => argflags::LOW,
            Half::Hi => argflags::HIGH,
        }
        | fmt;
    [o.num, t, f, 0]
}

/// The `USE_INST` for `i`.
pub fn lower(i: &Inst) -> UseInst {
    let mut u = UseInst {
        op: i.op.useasm(),
        flags1: 0,
        flags2: 0,
        flags3: 0,
        test: 0,
        args: [[0; 4]; 11],
        nargs: 0,
        label: None,
        second: None,
    };
    let m = i.mods;
    let set = |cond: bool, bit: u32| if cond { bit } else { 0 };
    let mut mask = 0;
    let push = |u: &mut UseInst, a: [u32; 4]| {
        u.args[u.nargs] = a;
        u.nargs += 1;
    };
    for (o, role) in i.args.iter().zip(i.roles()) {
        match role {
            Role::Dest => {
                mask = o.mask as u32;
                push(&mut u, reg(o));
            }
            Role::Target => {
                u.label = Some(o.num);
                push(&mut u, [0, regtype::LABEL, 0, 0]);
            }
            Role::VecSrc => {
                push(&mut u, reg(o));
                push(&mut u, [o.swizzle.0 as u32, regtype::SWIZZLE, 0, 0]);
            }
            _ => push(&mut u, reg(o)),
        }
    }
    if i.op.sample().is_some() {
        let f = if m.has(Mods::F32) {
            intsrcsel::F32
        } else if m.has(Mods::F16) {
            intsrcsel::F16
        } else {
            intsrcsel::NONE
        };
        let both = if m.has(Mods::F32) && m.has(Mods::F16) {
            intsrcsel::F16 + 1
        } else {
            f
        };
        push(&mut u, [both, regtype::INTSRCSEL, 0, 0]);
        // Without a repeat, a sample's mask selects one register.
        if i.repeat == 0 && mask == 0 {
            mask = 1;
        }
    }
    if i.op == Op::Phasimm {
        // USEASM_INTSRCSEL_*: the rate (PIXEL 0x3c, SAMPLE 0x3d, SELECTIVE 0x3e; both: a
        // value libusc rejects), the wait (PT 0x3f, VCULL 0x40, END 0x41, or no address
        // mode), the mode (PARALLEL 0x42, PERINSTANCE 0x43).
        let rate = match (m.has(Mods::SAMPLE), m.has(Mods::SELECTIVE)) {
            (false, false) => 0x3C,
            (true, false) => 0x3D,
            (false, true) => 0x3E,
            (true, true) => 0x41,
        };
        push(&mut u, [rate, regtype::INTSRCSEL, 0, 0]);
        let waits = [(Mods::WAITPT, 0x3F), (Mods::WAITVCULL, 0x40), (Mods::WAITEND, 0x41)];
        let mut set = waits.iter().filter(|&&(w, _)| m.has(w));
        let wait = match (set.next(), set.next()) {
            (None, _) => [0, regtype::ADDRESSMODE, 0, 0],
            (Some(&(_, n)), None) => [n, regtype::INTSRCSEL, 0, 0],
            _ => [0x3C, regtype::INTSRCSEL, 0, 0],
        };
        push(&mut u, wait);
        push(&mut u, [if m.has(Mods::PERINST) { 0x43 } else { 0x42 }, regtype::INTSRCSEL, 0, 0]);
    }
    if i.op == Op::Ima16 {
        // The second and third sources' formats: 16 bits, or a byte.
        let sel = |o: &Operand| match o.format {
            Format::U8 => intsrcsel::U8,
            Format::S8 => intsrcsel::S8,
            Format::O8 => intsrcsel::O8,
            _ => intsrcsel::U16,
        };
        let (b, c) = (&i.args[2], &i.args[3]);
        push(&mut u, [sel(b), regtype::INTSRCSEL, 0, 0]);
        push(&mut u, [sel(c), regtype::INTSRCSEL, 0, 0]);
    }
    if i.op == Op::Imae {
        // c's format (both: a value libusc rejects), carry out and in, the carry register.
        let f = match (m.has(Mods::S16), m.has(Mods::U32)) {
            (false, false) => intsrcsel::Z16,
            (true, false) => intsrcsel::S16,
            (false, true) => intsrcsel::U32,
            (true, true) => intsrcsel::NONE,
        };
        push(&mut u, [f, regtype::INTSRCSEL, 0, 0]);
        let cout = if m.has(Mods::COUT) { intsrcsel::COUT } else { intsrcsel::NONE };
        let cin = if m.has(Mods::CIN) { intsrcsel::CIN } else { intsrcsel::NONE };
        push(&mut u, [cout, regtype::INTSRCSEL, 0, 0]);
        push(&mut u, [cin, regtype::INTSRCSEL, 0, 0]);
        push(&mut u, [m.has(Mods::I1) as u32, regtype::FPINTERNAL, 0, 0]);
    }
    let vmov = matches!(i.op, Op::Vmov | Op::Vmovc | Op::Vmovcu8);
    u.flags1 = set(m.has(Mods::SKIPINV), flags1::SKIPINVALID)
        | set(m.has(Mods::F2), flags1::BIT2)
        | set(m.has(Mods::NOSCHED), flags1::NOSCHED)
        | set(m.has(Mods::END), flags1::END)
        | (i.repeat as u32) << flags1::REPEAT_SHIFT
        | mask << flags1::MASK_SHIFT
        | set(i.second.is_some(), flags1::DUAL)
        | set((i.second.is_some() || vmov) && m.has(Mods::F16), flags1::F16)
        | set(vmov && m.has(Mods::U8), flags1::U8)
        | i.pred.useasm() << flags1::PRED_SHIFT
        | set(i.test.is_some(), flags1::TEST);
    if let Some(t) = i.test {
        let (sign, zero, and) = t.cond.parts();
        u.test = sign
            | zero << test::ZERO_SHIFT
            | set(and, test::AND)
            | t.chan.useasm() << test::CHANSEL_SHIFT;
    }
    u.flags2 = set(m.has(Mods::SCALE), flags2::SCALE) | set(m.has(Mods::SIGNED), flags2::SIGNED);
    if vmov {
        u.flags2 |= set(m.has(Mods::I16), flags2::I16)
            | set(m.has(Mods::I32), flags2::I32)
            | set(m.has(Mods::F32), flags2::F32)
            | set(m.has(Mods::C10), flags2::C10);
    }
    u.flags3 = match (m.has(Mods::DATA), m.has(Mods::INFO)) {
        (true, true) => flags3::SAMPLEDATAANDINFO,
        (d, i) => set(d, flags3::SAMPLEDATA) | set(i, flags3::SAMPLEINFO),
    } | set(m.has(Mods::MINPACK), flags3::MINPACK)
        | set(m.has(Mods::FREEP), flags3::FREEP)
        | set(m.has(Mods::ALLINST), flags3::ALLINSTANCES)
        | set(m.has(Mods::ANYINST), flags3::ANYINSTANCES);
    if let Some(s) = &i.second {
        // The pair's mode, source configuration and masks as the encoder settles them.
        let plan = crate::encode::dual_plan(i);
        u.flags1 = u.flags1 & !(0xF << flags1::MASK_SHIFT)
            | (plan.masks[0] as u32) << flags1::MASK_SHIFT;
        u.flags3 |= plan.cfg << flags3::SRCCFG_SHIFT | set(plan.vec3, flags3::VEC3);
        let mut second = UseSecond {
            op: s.op.useasm(),
            flags1: (plan.masks[1] as u32) << flags1::MASK_SHIFT,
            args: [[0; 4]; 11],
            nargs: 0,
        };
        for (o, role) in s.args.iter().zip(s.op.roles()) {
            second.args[second.nargs] = reg(o);
            second.nargs += 1;
            if *role == Role::VecSrc {
                second.args[second.nargs] = [o.swizzle.0 as u32, regtype::SWIZZLE, 0, 0];
                second.nargs += 1;
            }
        }
        u.second = Some(second);
    }
    u
}
