//! Instructions to machine words: two 32-bit words each, w0 and w1 (the second holds the
//! opcode in its top five bits).
//!
//! Each family's layout is `libusc`'s (see the crate's documentation for how it was found and
//! is checked). Fields are named here by the bit they start at: `w1[24]` is bit 24 of the
//! second word.

use crate::isa::{
    Bank, Chan, Cond, DualOp, Format, Half, Inst, Mods, Op, Operand, PackFormat, Pred, SampleMode, Second,
    Swizzle, Test,
};

/// Why an instruction cannot be encoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Error {
    /// What is wrong.
    pub what: &'static str,
    /// The operand it is about (0 the first), if one.
    pub arg: Option<u8>,
}

type R<T> = Result<T, Error>;

const fn err<T>(what: &'static str) -> R<T> {
    Err(Error { what, arg: None })
}

fn at<T>(arg: usize, r: R<T>) -> R<T> {
    r.map_err(|e| Error {
        arg: Some(arg as u8),
        ..e
    })
}

/// The instruction's two words.
pub fn encode(i: &Inst) -> R<[u32; 2]> {
    let a = &i.args;
    // A data format only on a sample's coordinates (f16, c10) and ima16's b and c (bytes).
    for (k, o) in i.operands().iter().enumerate() {
        let ok = match o.format {
            Format::F32 => true,
            Format::F16 | Format::C10 => k == 1 && i.op.sample().is_some(),
            Format::U8 | Format::S8 | Format::O8 => matches!(k, 2 | 3) && i.op == Op::Ima16,
        };
        if !ok {
            return at(k, err("no such data format here"));
        }
    }
    // The complement only on a bitwise instruction's second source; a half only on imae's.
    for (k, o) in i.operands().iter().enumerate() {
        if o.inv && !(k == 2 && i.op.bitwise()) {
            return at(k, err("no ~ here"));
        }
        let byte = Format::BYTES.contains(&o.format);
        if o.half != Half::Whole && i.op != Op::Imae && !byte {
            return at(k, err("no half here"));
        }
    }
    if let Some(t) = i.test
        && !matches!(i.op, Op::Vmovc | Op::Vmovcu8)
    {
        return vtest(i, t);
    }
    if i.second.is_some() {
        return dual(i);
    }
    if i.op.dual().is_some() {
        return err("only in a dual-issue pair (`first + second`)");
    }
    match i.op {
        Op::Mov => mov(i),
        Op::Limm => limm(i),
        Op::Vmad => vmad(i),
        Op::Vmul | Op::Vadd | Op::Vfrc | Op::Vdsx | Op::Vdsy | Op::Vmin | Op::Vmax | Op::Vdp => {
            vec2(i)
        }
        Op::Vrcp | Op::Vrsq | Op::Vlog | Op::Vexp => vcomplex(i),
        Op::Vmov | Op::Vmovc | Op::Vmovcu8 => vmov(i),
        Op::Vpck(d, s) => vpck(i, d, s),
        Op::Smp1d
        | Op::Smp2d
        | Op::Smp3d
        | Op::Smp1dbias
        | Op::Smp2dbias
        | Op::Smp3dbias
        | Op::Smp1dreplace
        | Op::Smp2dreplace
        | Op::Smp3dreplace
        | Op::Smp1dgrad
        | Op::Smp2dgrad
        | Op::Smp3dgrad => smp(i),
        Op::Wdf => {
            only(i, Mods::NOSCHED, Preds::None, 0)?;
            if a[0].bank != Bank::Drc || a[0].num > 1 {
                return at(0, err("drc0 or drc1"));
            }
            Ok([0, 0xF920_0000 | flag(i, Mods::NOSCHED, 11) | a[0].num])
        }
        Op::Phas => {
            only(i, Mods::NOSCHED.with(Mods::END), Preds::None, 0)?;
            let (x, y) = (at(0, imm(&a[0], 7))?, at(1, imm(&a[1], 7))?);
            let w1 = 0xFA40_0000 | 3 << 16 | flag(i, Mods::NOSCHED, 11) | flag(i, Mods::END, 19);
            Ok([0xA000_0000 | x << 7 | y, w1])
        }
        Op::Phasimm => phasimm(i),
        Op::Emitstate | Op::Emitvertex => {
            only(
                i,
                Mods::NOSCHED.with(Mods::END).with(Mods::FREEP),
                Preds::None,
                0,
            )?;
            let (x, y) = (at(0, imm(&a[0], 2))?, at(1, imm(&a[1], 7))?);
            // The second operand: source 1 for the state, source 2 for the vertex.
            let (vertex, y) = if i.op == Op::Emitvertex {
                (1, y)
            } else {
                (0, y << 7)
            };
            let w1 = 0xFB20_4000
                | 3 << 16
                | vertex << 12
                | flag(i, Mods::NOSCHED, 11)
                | flag(i, Mods::END, 18)
                | x;
            Ok([0xA000_0000 | y | flag(i, Mods::FREEP, 21), w1])
        }
        Op::Br | Op::Ba => branch(i),
        Op::Ima16
        | Op::Iadd16
        | Op::Isub16
        | Op::Imul16
        | Op::Iaddu16
        | Op::Isubu16
        | Op::Imulu16 => ima16(i),
        Op::Imae => imae(i),
        _ => bitwise(i),
    }
}

/// Source slot 0 (`ima16`, `imae`): a temporary, or a primary (w1[2]); number at w0[20:14].
fn slot0(o: &Operand) -> R<u32> {
    match o.bank {
        Bank::Temp => Ok(0),
        Bank::Primary => Ok(1 << 2),
        _ => err("source bank not encodable (r or pa)"),
    }
}

/// A register number, or an immediate of 7 bits: −64..63 if `signed` (two's complement), else
/// 0..127 (`ima16`'s b and c, `imae`'s c: signed; `imae`'s b: as the instruction).
fn int_number(o: &Operand, signed: bool) -> R<u32> {
    if o.bank != Bank::Imm {
        return number(o, 7, false);
    }
    let v = o.num;
    let fits = if signed {
        v <= 63 || v >= 0xFFFF_FFC0
    } else {
        v <= 127
    };
    if !fits {
        return err(if signed {
            "immediate out of range (-64..63)"
        } else {
            "immediate out of range (0..127)"
        });
    }
    Ok(v & 0x7F)
}

/// The repeat count's field of the integer instructions: count − 1 at w1[14:12], up to 8.
fn int_repeat(i: &Inst) -> u32 {
    if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    }
}

/// `ima16` (10100, `EncodeIMA16Instruction`): d = a × b + c, 16 bits. a slot 0, b slot 1
/// (w0[13:7]), c slot 2 (w0[6:0]), each a register or (b, c) an immediate; −c w1[21]; signed
/// w1[11]; short predicate w1[26:25]; skip-invalid w1[23], no-schedule w1[22], end w1[18];
/// repeat up to 8. The shorthands are libusc's: `iadd16` a × #1 + b, `isub16` a × #1 − b,
/// `imul16` a × b + #0, each signed; the `u` ones unsigned.
fn ima16(i: &Inst) -> R<[u32; 2]> {
    let short = i.op != Op::Ima16;
    let mods = Mods::SKIPINV.with(Mods::NOSCHED).with(Mods::END);
    only(
        i,
        if short { mods } else { mods.with(Mods::SIGNED) },
        Preds::Int,
        8,
    )?;
    let one = Operand::imm(1);
    let zero = Operand::imm(0);
    let (a, b, c, signed) = match i.op {
        Op::Iadd16 | Op::Iaddu16 => (i.args[1], one, i.args[2], i.op == Op::Iadd16),
        Op::Isub16 | Op::Isubu16 => {
            // libusc negates b: −b given, it adds.
            let mut c = i.args[2];
            c.neg = !c.neg;
            (i.args[1], one, c, i.op == Op::Isub16)
        }
        Op::Imul16 | Op::Imulu16 => (i.args[1], i.args[2], zero, i.op == Op::Imul16),
        _ => (i.args[1], i.args[2], i.args[3], i.mods.has(Mods::SIGNED)),
    };
    // Which of the written operands each source came from (for the errors).
    let (ka, kb, kc) = match i.op {
        Op::Iadd16 | Op::Iaddu16 | Op::Isub16 | Op::Isubu16 => (1, 1, 2),
        Op::Imul16 | Op::Imulu16 => (1, 2, 2),
        _ => (1, 2, 3),
    };
    let d = &i.args[0];
    if d.mask > 1 {
        return at(0, err("one register written: no mask"));
    }
    at(ka, plain(&a))?;
    at(kb, plain(&b))?;
    if c.abs {
        return at(kc, err("no absolute value here"));
    }
    let dn = at(0, number(d, 7, false))?;
    let db = at(0, dest_bank(d))?;
    // b's and c's formats: 16 bits (0), or a byte of each lane, U8 1, S8 2, O8 3 (a
    // register's byte .lo or .hi; an immediate signed but in U8).
    let mut formats = [0u32; 2];
    let mut highs = [0u32; 2];
    for (n, (k, o)) in [(kb, &b), (kc, &c)].into_iter().enumerate() {
        formats[n] = match o.format {
            Format::F32 => 0,
            Format::U8 => 1,
            Format::S8 => 2,
            Format::O8 => 3,
            _ => return at(k, err("formats: u8, s8, o8 (16 bits without)")),
        };
        if o.bank == Bank::Imm {
            if o.half != Half::Whole {
                return at(k, err("no byte select on an immediate"));
            }
        } else if formats[n] != 0 && o.half == Half::Whole {
            return at(k, err("a byte is wanted: .lo or .hi"));
        } else if formats[n] == 0 && o.half != Half::Whole {
            return at(k, err("no half here"));
        }
        highs[n] = (o.half == Half::Hi) as u32;
    }
    let an = at(ka, number(&a, 7, false))?;
    let a1 = at(ka, slot0(&a))?;
    let bn = at(kb, int_number(&b, formats[0] != 1))?;
    let (b0, b1) = at(kb, slot1(&b, true))?;
    let cn = at(kc, int_number(&c, formats[1] != 1))?;
    let (c0, c1) = at(kc, slot2(&c, true))?;
    let w0 = dn << 21 | an << 14 | bn << 7 | cn | b0 | c0;
    let w1 = 0xA000_0000
        | pred(i.pred, Preds::Int)? << 25
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | (c.neg as u32) << 21
        | flag(i, Mods::END, 18)
        | b1
        | c1
        | int_repeat(i)
        | (signed as u32) << 11
        | formats[1] << 8
        | formats[0] << 6
        | highs[0] << 20
        | highs[1] << 5
        | a1
        | db;
    Ok([w0, w1])
}

/// `imae` (10101, `EncodeIMAEInstruction`): d = a × b + c, a and b 16-bit halves (`.hi`: a
/// w1[24], b w1[21]; b may be an immediate), c a half (`.hi` w1[20]) zero-extended, or with
/// `.s16` sign-extended (w1[7:6] 1), or with `.u32` all 32 bits (2; then an immediate too).
/// Slots as `ima16`'s; signed w1[11]; short predicate w1[26:25]; repeat up to 8. Carry in
/// `.cin` w1[9], out `.cout` w1[8], through the carry register i0 or (`.i1`, w1[15]) i1.
fn imae(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV
            .with(Mods::NOSCHED)
            .with(Mods::END)
            .with(Mods::SIGNED)
            .with(Mods::S16)
            .with(Mods::U32)
            .with(Mods::CIN)
            .with(Mods::COUT)
            .with(Mods::I1),
        Preds::Int,
        8,
    )?;
    if i.mods.has(Mods::I1) && !i.mods.has(Mods::CIN) && !i.mods.has(Mods::COUT) {
        return err(".i1 is the carry register: with .cin or .cout");
    }
    let (d, a, b, c) = (&i.args[0], &i.args[1], &i.args[2], &i.args[3]);
    let fmt = match (i.mods.has(Mods::S16), i.mods.has(Mods::U32)) {
        (false, false) => 0,
        (true, false) => 1,
        (false, true) => 2,
        (true, true) => return err(".s16 or .u32, not both"),
    };
    if d.mask > 1 {
        return at(0, err("one register written: no mask"));
    }
    if d.half != Half::Whole {
        return at(0, err("no half here"));
    }
    for (k, o) in [(1, a), (2, b), (3, c)] {
        at(k, plain(o))?;
        let whole = o.half == Half::Whole;
        // An immediate has no half; a register a half, but c with .u32 none.
        let ok = if o.bank == Bank::Imm {
            whole
        } else if k == 3 && fmt == 2 {
            whole
        } else {
            !whole
        };
        if !ok {
            return at(
                k,
                err(if whole {
                    "a half is wanted (.lo or .hi)"
                } else {
                    "no half here"
                }),
            );
        }
    }
    if c.bank == Bank::Imm && fmt != 2 {
        return at(3, err("an immediate c only with .u32"));
    }
    let hi = |o: &Operand| (o.half == Half::Hi) as u32;
    let dn = at(0, number(d, 7, false))?;
    let db = at(0, dest_bank(d))?;
    let an = at(1, number(a, 7, false))?;
    let a1 = at(1, slot0(a))?;
    let bn = at(2, int_number(b, i.mods.has(Mods::SIGNED)))?;
    let (b0, b1) = at(2, slot1(b, true))?;
    let cn = at(3, int_number(c, true))?;
    let (c0, c1) = at(3, slot2(c, true))?;
    let w0 = dn << 21 | an << 14 | bn << 7 | cn | b0 | c0;
    let w1 = 0xA800_0000
        | pred(i.pred, Preds::Int)? << 25
        | hi(a) << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | hi(b) << 21
        | hi(c) << 20
        | flag(i, Mods::END, 18)
        | b1
        | c1
        | int_repeat(i)
        | flag(i, Mods::I1, 15)
        | flag(i, Mods::SIGNED, 11)
        | flag(i, Mods::CIN, 9)
        | flag(i, Mods::COUT, 8)
        | fmt << 6
        | a1
        | db;
    Ok([w0, w1])
}

/// A bitwise instruction's second source as an immediate, as libusc puts it: 16 bits, rotated
/// right by the count until the rest is zero (the hardware rotates it back), else the same of
/// its complement with the complement flag turned over. Returns (16 bits, count, complement).
fn bitwise_immediate(v: u32, inv: bool) -> R<(u32, u32, bool)> {
    for (value, inv) in [(v, inv), (!v, !inv)] {
        let mut x = value;
        for rot in 0..32 {
            if x <= 0xFFFF {
                return Ok((x, rot, inv));
            }
            x = x.rotate_right(1);
        }
    }
    err("immediate not 16 bits rotated (nor its complement)")
}

/// `and`, `or` (01010), `xor` (01011), `shl`, `rol` (01100), `shr`, `asr` (01101): the second
/// of each pair w1[3]. Dest w0[27:21], a slot 1 w0[13:7], b slot 2 w0[6:0] (32-bit fields);
/// b may be complemented (w1[11]) and an immediate of 16 bits, rotated (w1[10:6]): its bits
/// 6:0 at w0[6:0], 13:7 at w0[20:14], 15:14 at w1[5:4].
fn bitwise(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV
            .with(Mods::F2)
            .with(Mods::NOSCHED)
            .with(Mods::END),
        Preds::Long,
        16,
    )?;
    let (opcode, op2) = match i.op {
        Op::And => (0b01010, 0),
        Op::Or => (0b01010, 1),
        Op::Xor => (0b01011, 0),
        Op::Shl => (0b01100, 0),
        Op::Rol => (0b01100, 1),
        Op::Shr => (0b01101, 0),
        _ => (0b01101, 1), // asr
    };
    let (d, a, b) = (&i.args[0], &i.args[1], &i.args[2]);
    if d.mask > 1 {
        return at(0, err("one register written: no mask"));
    }
    at(1, plain(a))?;
    at(2, plain(b))?;
    let dn = at(0, number(d, 7, false))?;
    let db = at(0, dest_bank(d))?;
    let an = at(1, number(a, 7, false))?;
    let (a0, a1) = at(1, slot1(a, true))?;
    let (b0, b1, inv, rot) = if b.bank == Bank::Imm {
        let (v, rot, inv) = at(2, bitwise_immediate(b.num, b.inv))?;
        let w0 = 0x2000_0000 | (v & 0x7F) | (v >> 7 & 0x7F) << 14;
        (w0, 1 << 16 | (v >> 14) << 4, inv, rot)
    } else {
        let bn = at(2, number(b, 7, false))?;
        let (b0, b1) = at(2, slot2(b, true))?;
        (b0 | bn, b1, b.inv, 0)
    };
    let rpt = if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    let w0 = a0 | b0 | dn << 21 | an << 7;
    let w1 = opcode << 27
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | flag(i, Mods::F2, 20)
        | flag(i, Mods::END, 18)
        | a1
        | b1
        | rpt
        | (inv as u32) << 11
        | rot << 6
        | op2 << 3
        | db;
    Ok([w0, w1])
}

/// `phasimm` (11111, `EncodePHASInstruction`'s immediate form, w1[18]): the next phase's
/// address at w0[19:0], its temporaries / 4 at w1[7:0]; the rate w1[12:11] (pixel 0,
/// selective 1, sample 2), the wait w1[10:8] (none 0, punch-through 1, vertex culling 2, end
/// 7), per instance w1[13], end w1[19].
fn phasimm(i: &Inst) -> R<[u32; 2]> {
    let waits = Mods::WAITPT.with(Mods::WAITVCULL).with(Mods::WAITEND);
    only(
        i,
        Mods::END
            .with(Mods::SAMPLE)
            .with(Mods::SELECTIVE)
            .with(Mods::PERINST)
            .with(waits),
        Preds::None,
        0,
    )?;
    let rate = match (i.mods.has(Mods::SAMPLE), i.mods.has(Mods::SELECTIVE)) {
        (false, false) => 0,
        (false, true) => 1,
        (true, false) => 2,
        _ => return err("one rate: .sample or .selective"),
    };
    let wait = match (i.mods.0 & waits.0) >> 18 {
        0 => 0,
        1 => 1,
        2 => 2,
        4 => 7,
        _ => return err("one wait: .waitpt, .waitvcull or .waitend"),
    };
    let next = at(0, imm(&i.args[0], BRANCH_BITS))?;
    let temps = at(1, imm(&i.args[1], 10))?;
    if temps & 3 != 0 {
        return at(1, err("temporaries: a multiple of 4"));
    }
    let w1 = 0xFA44_0000
        | flag(i, Mods::END, 19)
        | flag(i, Mods::PERINST, 13)
        | rate << 11
        | wait << 8
        | temps >> 2;
    Ok([next, w1])
}

/// The furthest a branch reaches: `br` −2^19..2^19 − 1 instructions from itself, `ba` up to
/// instruction 2^20 − 1 (the target field is 20 bits).
pub const BRANCH_BITS: u32 = 20;

/// `br`, `ba` (11111, w1[6] relative): the target at w0[19:0] (relative: two's complement),
/// all instances w0[20], any instance w0[21] (only without a predicate), no-schedule w1[11].
fn branch(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::NOSCHED.with(Mods::ALLINST).with(Mods::ANYINST),
        Preds::Long,
        0,
    )?;
    if i.pred == Pred::Pn {
        return err("predicate not encodable on this instruction");
    }
    if i.pred != Pred::None && (i.mods.has(Mods::ALLINST) || i.mods.has(Mods::ANYINST)) {
        return err(".allinst and .anyinst only without a predicate");
    }
    let t = &i.args[0];
    if t.bank != Bank::Imm {
        return at(0, err("a label or an immediate is wanted"));
    }
    let mask = (1 << BRANCH_BITS) - 1;
    let relative = i.op == Op::Br;
    let target = if relative {
        let n = t.num as i32;
        if !(-(1 << (BRANCH_BITS - 1))..1 << (BRANCH_BITS - 1)).contains(&n) {
            return at(0, err("branch too far"));
        }
        t.num & mask
    } else {
        if t.num > mask {
            return at(0, err("branch target out of range"));
        }
        t.num
    };
    let w0 = target | flag(i, Mods::ALLINST, 20) | flag(i, Mods::ANYINST, 21);
    let w1 = 0xF800_0000
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::NOSCHED, 11)
        | (relative as u32) << 6;
    Ok([w0, w1])
}

/// Which predicate encoding a family has.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Preds {
    /// None at all.
    None,
    /// Three bits: p0 1, p1 2, p2 3, p3 4, !p0 5, !p1 6, pn 7.
    Long,
    /// Three bits, the vector order: p0 1, p1 2, p2 3, !p0 4, !p1 5, !p2 6, pn 7.
    Vector,
    /// Two bits (`vmad`): p0 1, !p0 2, pn 3.
    Short,
    /// Two bits, the integer instructions' (`ima16`, `imae`): p0 1, p1 2, !p0 3.
    Int,
}

fn pred(p: Pred, kind: Preds) -> R<u32> {
    use Pred::*;
    let code = match (kind, p) {
        (_, None) => Some(0),
        (Preds::None, _) => Option::None,
        (Preds::Long, P0) => Some(1),
        (Preds::Long, P1) => Some(2),
        (Preds::Long, P2) => Some(3),
        (Preds::Long, P3) => Some(4),
        (Preds::Long, NotP0) => Some(5),
        (Preds::Long, NotP1) => Some(6),
        (Preds::Long, Pn) => Some(7),
        (Preds::Vector, P0) => Some(1),
        (Preds::Vector, P1) => Some(2),
        (Preds::Vector, P2) => Some(3),
        (Preds::Vector, NotP0) => Some(4),
        (Preds::Vector, NotP1) => Some(5),
        (Preds::Vector, NotP2) => Some(6),
        (Preds::Vector, Pn) => Some(7),
        (Preds::Short, P0) => Some(1),
        (Preds::Short, NotP0) => Some(2),
        (Preds::Short, Pn) => Some(3),
        (Preds::Int, P0) => Some(1),
        (Preds::Int, P1) => Some(2),
        (Preds::Int, NotP0) => Some(3),
        _ => Option::None,
    };
    code.ok_or(Error {
        what: "predicate not encodable on this instruction",
        arg: Option::None,
    })
}

/// Checks the modifiers, predicate and repeat against what the family takes.
fn only(i: &Inst, mods: Mods, preds: Preds, max_repeat: u8) -> R<()> {
    if i.mods.0 & !mods.0 != 0 {
        return err("modifier not taken by this instruction");
    }
    if i.repeat > max_repeat {
        return err("repeat not taken (or too large) on this instruction");
    }
    pred(i.pred, preds).map(|_| ())
}

fn flag(i: &Inst, m: Mods, bit: u32) -> u32 {
    (i.mods.has(m) as u32) << bit
}

fn imm(o: &Operand, bits: u32) -> R<u32> {
    if o.bank != Bank::Imm {
        return err("an immediate is wanted");
    }
    if bits < 32 && o.num >> bits != 0 {
        return err("immediate out of range");
    }
    Ok(o.num)
}

fn plain(o: &Operand) -> R<()> {
    if o.neg || o.abs {
        return err("no negate or absolute value here");
    }
    Ok(())
}

/// A register number for a field of `bits` bits; `pair`: a 64-bit register (even, halved).
fn number(o: &Operand, bits: u32, pair: bool) -> R<u32> {
    if o.bank == Bank::Const && o.num > 63 {
        return err("constant number out of range (c0..c63)");
    }
    let n = if pair && !matches!(o.bank, Bank::Const | Bank::Imm) {
        if o.num & 1 != 0 {
            return err("register pair: an even number is wanted");
        }
        o.num >> 1
    } else {
        o.num
    };
    // The last four values of a field are not temporaries (r124.. in a 32-bit field,
    // r120.. in a pair field: libusc rejects them).
    let last = if o.bank == Bank::Temp {
        (1 << bits) - 5
    } else {
        (1 << bits) - 1
    };
    if n > last {
        return err("register number out of range");
    }
    Ok(n)
}

/// A destination in the usual banks: the bits of w1 (bank at w1[0], the extended bank bit at
/// w1[19]).
fn dest_bank(o: &Operand) -> R<u32> {
    match o.bank {
        Bank::Temp => Ok(0),
        Bank::Output => Ok(1),
        Bank::Primary => Ok(2),
        Bank::Secondary => Ok(1 << 19),
        _ => err("destination bank not encodable"),
    }
}

/// A source in one of the two usual slots: (the two-bit bank, the extended bank bit).
fn src_bank(o: &Operand, special: bool) -> R<(u32, u32)> {
    match o.bank {
        Bank::Temp => Ok((0, 0)),
        Bank::Output => Ok((1, 0)),
        Bank::Primary => Ok((2, 0)),
        Bank::Secondary => Ok((3, 0)),
        Bank::Const if special => Ok((1, 1)),
        Bank::Imm if special => Ok((2, 1)),
        _ => err("source bank not encodable"),
    }
}

/// Source slot 1: bank w0[30], extended w1[17]. Returns (w0, w1) bits.
fn slot1(o: &Operand, special: bool) -> R<(u32, u32)> {
    let (b, x) = src_bank(o, special)?;
    Ok((b << 30, x << 17))
}

/// Source slot 2: bank w0[28], extended w1[16].
fn slot2(o: &Operand, special: bool) -> R<(u32, u32)> {
    let (b, x) = src_bank(o, special)?;
    Ok((b << 28, x << 16))
}

fn mov(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV
            .with(Mods::F2)
            .with(Mods::NOSCHED)
            .with(Mods::END),
        Preds::Long,
        16,
    )?;
    let (d, s) = (&i.args[0], &i.args[1]);
    if d.mask > 1 {
        return at(0, err("mov writes one register: no mask"));
    }
    at(1, plain(s))?;
    let dn = at(0, number(d, 7, false))?;
    let db = at(0, dest_bank(d))?;
    let sn = at(1, number(s, 7, false))?;
    let (s0, s1) = at(1, slot1(s, true))?;
    let rpt = if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    let w0 = 0x2000_0000 | dn << 21 | sn << 7 | s0;
    let w1 = 0x5001_0008
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | flag(i, Mods::F2, 20)
        | flag(i, Mods::END, 18)
        | rpt
        | s1
        | db;
    Ok([w0, w1])
}

fn limm(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV.with(Mods::NOSCHED).with(Mods::END),
        Preds::Long,
        0,
    )?;
    let d = &i.args[0];
    if d.mask > 1 {
        return at(0, err("limm writes one register: no mask"));
    }
    let v = at(1, imm(&i.args[1], 32))?;
    let dn = at(0, number(d, 7, false))?;
    let db = at(0, dest_bank(d))?;
    let w0 = (v & 0x1F_FFFF) | dn << 21;
    let w1 = 0xFC20_0000
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | flag(i, Mods::END, 18)
        | (v >> 30) << 16
        | (v >> 26 & 0xF) << 12
        | pred(i.pred, Preds::Long)? << 9
        | (v >> 21 & 0x1F) << 4
        | db;
    Ok([w0, w1])
}

/// The swizzles each `vmad` source takes, by code.
pub(crate) const VMAD_A: [Swizzle; 8] = swizzles(*b"xxxxyyyyzzzzwwwwxyzwyzxwxywwzwxy");
pub(crate) const VMAD_B: [Swizzle; 8] = swizzles(*b"xxxxyyyyzzzzwwwwxyzwxyyzyywwwyzw");
pub(crate) const VMAD_C: [Swizzle; 8] = swizzles(*b"xxxxyyyyzzzzwwwwxyzwxzwwxxyzxyzz");
/// Those of the second source of the two-source vector instructions.
pub(crate) const VEC2_B: [Swizzle; 16] =
    swizzles(*b"xxxxyyyyzzzzwwwwxyzwyzwwxyzzxxyzxyxyxywzzxywzwzwyzxzxxyyxzwwxyz1");

const fn swizzles<const N: usize, const C: usize>(s: [u8; C]) -> [Swizzle; N] {
    let mut out = [Swizzle(0); N];
    let mut i = 0;
    while i < N {
        let mut sel = [0u8; 4];
        let mut l = 0;
        while l < 4 {
            let c = s[4 * i + l];
            let mut k = 0;
            while Swizzle::CHARS[k] != c {
                k += 1;
            }
            sel[l] = k as u8;
            l += 1;
        }
        out[i] = Swizzle::new(sel);
        i += 1;
    }
    out
}

fn table(t: &[Swizzle], s: Swizzle) -> R<u32> {
    t.iter()
        .position(|&x| x == s)
        .map(|c| c as u32)
        .ok_or(Error {
            what: "swizzle not encodable on this source",
            arg: None,
        })
}

/// A vector destination: two single-precision lanes, the mask x 1, y 2.
fn vec_mask(d: &Operand) -> R<u32> {
    if d.mask == 0 || d.mask > 3 {
        return err("mask: x, y or xy");
    }
    Ok(d.mask as u32)
}

fn vmad(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV.with(Mods::F2).with(Mods::NOSCHED),
        Preds::Short,
        0,
    )?;
    let [d, a, b, c, ..] = &i.args;
    let mask = at(0, vec_mask(d))?;
    let dn = at(0, number(d, 6, true))?;
    let db = at(0, dest_bank(d))?;
    let an = at(1, number(a, 6, true))?;
    let ab = match a.bank {
        Bank::Temp => 0,
        Bank::Primary => 1 << 2,
        _ => return at(1, err("source bank not encodable")),
    };
    if c.neg && c.abs {
        return at(3, err("-|c| not checked"));
    }
    let bn = at(2, number(b, 6, true))?;
    let (b0, b1) = at(2, slot1(b, true))?;
    let cn = at(3, number(c, 6, true))?;
    let (c0, c1) = at(3, slot2(c, true))?;
    let sa = at(1, table(&VMAD_A, a.swizzle))?;
    let sb = at(2, table(&VMAD_B, b.swizzle))?;
    let sc = at(3, table(&VMAD_C, c.swizzle))?;
    let w0 = b0 | c0 | dn << 22 | (sb & 3) << 20 | (sa & 3) << 18 | an << 12 | bn << 6 | cn;
    let w1 = pred(i.pred, Preds::Short)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | (sa >> 2) << 21
        | flag(i, Mods::F2, 20)
        | (a.abs as u32) << 18
        | b1
        | c1
        | sc << 13
        | (sb >> 2) << 12
        | flag(i, Mods::NOSCHED, 11)
        | mask << 7
        | (b.abs as u32) << 6
        | ((a.neg != b.neg) as u32) << 5
        | (c.abs as u32) << 4
        | (c.neg as u32) << 3
        | ab
        | db;
    Ok([w0, w1])
}

fn vec2(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV.with(Mods::F2).with(Mods::NOSCHED),
        Preds::Vector,
        0,
    )?;
    let [d, a, b, _, ..] = &i.args;
    let op2 = match i.op {
        Op::Vmul => 0,
        Op::Vadd => 1,
        Op::Vfrc => 2,
        Op::Vdsx => 3,
        Op::Vdsy => 4,
        Op::Vmin => 5,
        Op::Vmax => 6,
        _ => 7, // vdp
    };
    let mask = at(0, vec_mask(d))?;
    let dn = at(0, number(d, 6, true))?;
    let db = at(0, dest_bank(d))?;
    let an = at(1, number(a, 6, true))?;
    if matches!(a.bank, Bank::Output | Bank::Primary | Bank::Secondary) && an > 62 {
        return at(
            1,
            err("register number out of range (four components past it)"),
        );
    }
    let (a0, a1) = at(1, slot1(a, true))?;
    let bn = at(2, number(b, 6, true))?;
    let (b0, b1) = at(2, slot2(b, true))?;
    if b.bank == Bank::Imm {
        return at(2, err("no immediate as the second source"));
    }
    if b.neg && i.op != Op::Vmul {
        return at(2, err("negate the first source"));
    }
    // The first source takes any swizzle, a lane's select at a time.
    let s = a.swizzle;
    let (l0, l1, l2, l3) = (
        s.lane(0) as u32,
        s.lane(1) as u32,
        s.lane(2) as u32,
        s.lane(3) as u32,
    );
    let sb = at(2, table(&VEC2_B, b.swizzle))?;
    let w0 = a0 | b0 | dn << 22 | (l2 & 1) << 21 | l1 << 18 | l0 << 15 | op2 << 12 | an << 6 | bn;
    let w1 = 0x0800_0000
        | pred(i.pred, Preds::Vector)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | (l3 >> 1) << 21
        | flag(i, Mods::F2, 20)
        | (l3 & 1) << 18
        | a1
        | b1
        | sb << 12
        | flag(i, Mods::NOSCHED, 11)
        | mask << 7
        | (a.abs as u32) << 6
        | ((a.neg != b.neg) as u32) << 5
        | (b.abs as u32) << 4
        | (l2 >> 1) << 2
        | db;
    Ok([w0, w1])
}

/// A two-source vector instruction with a test (01001): it writes the predicate, and its
/// result unless the destination is `_`.
fn vtest(i: &Inst, t: Test) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV.with(Mods::F2).with(Mods::NOSCHED),
        Preds::Long,
        4,
    )?;
    let [d, p, a, b, ..] = &i.args;
    // The ALU operation at w0[17:14]; vadd with -b subtracts (libusc's VSUB).
    let op2 = match i.op {
        Op::Vadd if b.neg => 0xE,
        Op::Vadd => 2,
        Op::Vfrc => 3,
        Op::Vdp => 8,
        Op::Vmin => 9,
        Op::Vmax => 0xA,
        Op::Vdsx => 0xB,
        Op::Vdsy => 0xC,
        Op::Vmul => 0xD,
        _ => return err("no test on this instruction (yet)"),
    };
    if d.mask != 1 {
        return at(0, err("a test writes x: no mask"));
    }
    if p.bank != Bank::Pred || p.num > 3 {
        return at(1, err("the predicate written: p0..p3"));
    }
    if (t.chan == Chan::PerChan || i.repeat > 1) && p.num != 0 {
        return at(
            1,
            err("per channel or repeated, the predicate written is p0"),
        );
    }
    if a.abs {
        return at(2, err("no absolute value in a test"));
    }
    if b.abs {
        return at(3, err("no absolute value in a test"));
    }
    if b.neg && i.op != Op::Vadd {
        return at(3, err("negate the first source (vadd: -b subtracts)"));
    }
    if a.swizzle != Swizzle::XYZW {
        return at(2, err("the first source of a test: no swizzle"));
    }
    let b_x = match b.swizzle {
        Swizzle::XYZW => 0,
        Swizzle::XXXX => 1,
        _ => return at(3, err("the second source of a test: xyzw or xxxx")),
    };
    // The destination, or none: the bank bits of a special destination and no write-back.
    let (dn, db, wb) = if d.bank == Bank::Discard {
        if d.num != 0 {
            return at(0, err("_ has no number"));
        }
        (0, 1 << 19 | 1, 0)
    } else {
        (at(0, number(d, 7, true))?, at(0, dest_bank(d))?, 1)
    };
    let an = at(2, number(a, 7, true))?;
    let (a0, a1) = at(2, slot1(a, true))?;
    if b.bank == Bank::Imm {
        return at(3, err("no immediate as the second source"));
    }
    let bn = at(3, number(b, 7, true))?;
    let (b0, b1) = at(3, slot2(b, true))?;
    let rpt = if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    let (sign, zero, and) = t.cond.parts();
    let chan = match t.chan {
        Chan::PerChan => 6,
        c => c.useasm(),
    };
    let w0 = a0 | b0 | dn << 21 | wb << 20 | op2 << 14 | an << 7 | bn;
    let w1 = 0x4800_0000
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | flag(i, Mods::F2, 20)
        | (a.neg as u32) << 18
        | a1
        | b1
        | 1 << 15 // F32
        | b_x << 14
        | rpt
        | sign << 10
        | zero << 8
        | (and as u32) << 7
        | chan << 4
        | p.num << 2
        | db;
    Ok([w0, w1])
}

fn vcomplex(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV
            .with(Mods::F2)
            .with(Mods::NOSCHED)
            .with(Mods::END),
        Preds::Long,
        16,
    )?;
    let [d, s, _, _, ..] = &i.args;
    let op2 = match i.op {
        Op::Vrcp => 0,
        Op::Vrsq => 1,
        Op::Vlog => 2,
        _ => 3, // vexp
    };
    let mask = at(0, vec_mask(d))?;
    let dn = at(0, number(d, 7, true))?;
    let db = at(0, dest_bank(d))?;
    let sn = at(1, number(s, 7, true))?;
    let (s0, s1) = at(1, slot1(s, true))?;
    if s.comp > 3 {
        return at(1, err("component: x, y, z or w"));
    }
    let rpt = if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    let w0 = s0 | dn << 21 | sn << 7 | mask;
    let w1 = 0x3000_0000
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::F2, 20)
        | flag(i, Mods::END, 18)
        | s1
        | rpt
        | flag(i, Mods::NOSCHED, 11)
        | op2 << 9
        | (s.abs as u32) << 6
        | (s.neg as u32) << 5
        | (s.comp as u32) << 3
        | db;
    Ok([w0, w1])
}

/// `vmov`'s data formats in their order (the code at w1[10:8]).
pub(crate) const VMOV_FORMATS: [Mods; 6] = [Mods::U8, Mods::I16, Mods::I32, Mods::C10, Mods::F16, Mods::F32];

/// `vmov` (00111, `EncodeVecMovInstruction`): dest w0[23:18], source slot 1 w0[11:6] (6-bit
/// fields; pairs halved for C10, F16, F32), its swizzle w1[6:3] (the table of the two-source
/// vector instructions' second source; `xyzw` alone but in F16 and F32); the format w1[10:8]
/// (U8 0, I16 1, I32 2, C10 3, F16 4, F32 5); the mask w0[27:24] (0xf; F16 xy 1, zw 4, xyzw
/// 5; F32 x 1, y 2, xy 3); long predicate w1[26:24], skip-invalid w1[23], `.f2` w1[20], end
/// w1[18], no-schedule w1[11]; repeat − 1 at w1[13:12], up to 4.
///
/// `vmovc`, `vmovcu8` (w1[15:14] 1, 2): the same, with the tested source at w0[17:12] (a
/// temporary, or a primary w1[2]; `vmovcu8`'s component z w1[21]), a slot 1, b slot 2
/// (w0[5:0]), the swizzle a bare operand; the condition eq 0, ne w1[7], lt w1[22], le both.
fn vmov(i: &Inst) -> R<[u32; 2]> {
    let formats = VMOV_FORMATS.iter().fold(Mods(0), |m, &f| m.with(f));
    only(
        i,
        Mods::SKIPINV
            .with(Mods::F2)
            .with(Mods::NOSCHED)
            .with(Mods::END)
            .with(formats),
        Preds::Long,
        4,
    )?;
    let mut set = VMOV_FORMATS.iter().enumerate().filter(|(_, f)| i.mods.has(**f));
    let fmt = match (set.next(), set.next()) {
        (Some((k, _)), None) => k as u32,
        _ => return err("one format: .u8 .i16 .i32 .c10 .f16 .f32"),
    };
    let d = &i.args[0];
    let mask = match (fmt, d.mask) {
        (0..=3, 0xF) => 0xF,
        (4, 0x3) => 1,
        (4, 0xC) => 4,
        (4, 0xF) => 5,
        (5, m @ 1..=3) => m as u32,
        _ => {
            return at(
                0,
                err("mask: xyzw (.f16 xy, zw or xyzw; .f32 x, y or xy)"),
            );
        }
    };
    let pair = fmt >= 3;
    let dn = at(0, number(d, 6, pair))?;
    let db = at(0, dest_bank(d))?;
    // The move's own fields: (kind, w0, w1, the slot 1 source, the swizzle and its operand).
    let (kind, mut w0, mut w1, s, swizzle, s_at) = match i.op {
        Op::Vmov => {
            if i.test.is_some() {
                return err("no test on vmov (vmovc)");
            }
            (0, 0, 0, &i.args[1], i.args[1].swizzle, 1)
        }
        _ => {
            let t = i.test.ok_or(Error {
                what: "a condition: .teq .tne .tlt .tle",
                arg: None,
            })?;
            let cond = match (t.cond, t.chan) {
                (Cond::Eq, Chan::C0) => 0,
                (Cond::Ne, Chan::C0) => 1 << 7,
                (Cond::Lt, Chan::C0) => 1 << 22,
                (Cond::Le, Chan::C0) => 1 << 22 | 1 << 7,
                (_, Chan::C0) => return err("conditions: .teq .tne .tlt .tle"),
                _ => return err("no channel select here"),
            };
            let (tst, b) = (&i.args[1], &i.args[3]);
            at(1, plain(tst))?;
            let tb = match tst.bank {
                Bank::Temp => 0,
                Bank::Primary => 1 << 2,
                _ => return at(1, err("the test's source: r or pa")),
            };
            let comp = match (i.op, tst.comp) {
                (_, 0) => 0,
                (Op::Vmovcu8, 2) => 1 << 21,
                _ => return at(1, err("the test's source: component x (vmovcu8: x or z)")),
            };
            let tn = at(1, number(tst, 6, pair))?;
            at(3, plain(b))?;
            let bn = at(3, number(b, 6, pair))?;
            let (b0, b1) = at(3, slot2(b, true))?;
            let sw = &i.args[4];
            if sw.bank != Bank::Swizzle {
                return at(4, err("a swizzle is wanted"));
            }
            let kind = if i.op == Op::Vmovc { 1 } else { 2 };
            (kind, tn << 12 | b0 | bn, cond | comp | tb | b1, &i.args[2], Swizzle(sw.num as u16), 4)
        }
    };
    at(2.min(s_at), plain(s))?;
    let sn = at(2.min(s_at), number(s, 6, pair))?;
    let (s0, s1) = at(2.min(s_at), slot1(s, true))?;
    if fmt < 4 && swizzle != Swizzle::XYZW {
        return at(s_at, err("a swizzle only in .f16 and .f32"));
    }
    let sw = at(s_at, table(&VEC2_B, swizzle))?;
    let rpt = if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    w0 |= s0 | mask << 24 | dn << 18 | sn << 6;
    w1 |= 0x3800_0000
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::F2, 20)
        | flag(i, Mods::END, 18)
        | s1
        | kind << 14
        | rpt
        | flag(i, Mods::NOSCHED, 11)
        | fmt << 8
        | sw << 3
        | db;
    Ok([w0, w1])
}

/// The packs (`EncodeVecPackInstruction`). Which lanes the mask may write, and where each
/// written lane's select goes, depend on the formats:
///
/// - sparse (float to float, a float and C10, U8 and a float scaled): each lane's select in
///   its own slot, any mask (to F32 at most x and y);
/// - otherwise the written lanes' selects in consecutive slots, two at most: to bytes or C10
///   any mask but three lanes, four repeating the first two (`abab`); to 16 bits or F16
///   lanes x and y; to F32 x alone.
///
/// The select slots: 0 w0[1:0] (from F32 w0[0] and w0[7]), 1 w0[17:16], 2 w0[15:14], 3
/// w0[20:19]. From F32 two pairs in slots 1 and 2; from F16 or C10 one pair in slot 1; from
/// an integer format one register in slot 1. Without a second source, slot 2 is the
/// immediate 0.
fn vpck(i: &Inst, df: PackFormat, sf: PackFormat) -> R<[u32; 2]> {
    use PackFormat::*;
    only(
        i,
        Mods::SKIPINV
            .with(Mods::F2)
            .with(Mods::NOSCHED)
            .with(Mods::SCALE)
            .with(Mods::END),
        Preds::Long,
        16,
    )?;
    let scale = i.mods.has(Mods::SCALE);
    if scale && df.is_float() == sf.is_float() {
        return err(".scale: between an integer format and a float only");
    }
    let d = &i.args[0];
    let mask = d.mask as u32;
    if mask == 0 || mask > 0xF {
        return at(0, err("mask: the lanes written"));
    }
    let integer = if df.is_float() { sf } else { df };
    let sparse = (df.is_float() && sf.is_float())
        || (df.is_float() != sf.is_float() && (integer == C10 || (integer == U8 && scale)));
    let (lanes, replicate) = match (sparse, df) {
        (true, F32) => (2, false),
        (true, _) => (4, false),
        (false, F32) => (1, false),
        (false, U16 | S16 | F16) => (2, false),
        (false, _) => (4, true),
    };
    let count = mask.count_ones();
    let highest = 31 - mask.leading_zeros();
    if replicate && count == 3 {
        return at(0, err("mask: one, two or four lanes, not three"));
    }
    if !replicate && (highest >= lanes || (!sparse && count > 2)) {
        return at(0, err("mask: a lane this pack cannot write"));
    }
    let dn = at(0, number(d, 7, false))?;
    let db = at(0, dest_bank(d))?;
    // The sources: pairs from F16, F32 and C10, a register from the integer formats.
    let zero = Operand::imm(0);
    let pair = matches!(sf, F16 | F32 | C10);
    let (a, b, s_at) = if sf == F32 {
        (&i.args[1], &i.args[2], 3)
    } else {
        (&i.args[1], &zero, 2)
    };
    at(1, plain(a))?;
    at(2, plain(b))?;
    let an = if pair {
        at(1, number(a, 6, true))? << 8
    } else {
        at(1, number(a, 7, false))? << 7
    };
    let (a0, a1) = at(1, slot1(a, true))?;
    let bn = at(2, number(b, 6, true))?;
    let (b0, b1) = at(2, slot2(b, true))?;
    let s = &i.args[s_at];
    if s.bank != Bank::Swizzle {
        return at(s_at, err("a swizzle is wanted"));
    }
    let sw = s.num;
    if replicate && mask == 0xF && (sw & 7 != sw >> 6 & 7 || sw >> 3 & 7 != sw >> 9 & 7) {
        return at(s_at, err("four lanes: the third and fourth repeat the first two selects"));
    }
    let mut slots = [0u32; 4];
    let mut k = 0;
    for ch in 0..4 {
        if mask >> ch & 1 == 0 {
            continue;
        }
        let sel = sw >> (3 * ch) & 7;
        if sel > 3 {
            return at(s_at, err("swizzle: x, y, z or w in each lane written"));
        }
        if matches!(sf, U16 | S16) && sel > 1 {
            return at(s_at, err("swizzle: x or y from 16 bits"));
        }
        let slot = if sparse { ch } else { k };
        k += 1;
        slots[slot as usize] = sel;
    }
    // Lane 0's select: from F32 its low bit w0[0] and its high bit w0[7]; else w0[1:0],
    // where slot 2 holds the immediate 0.
    let l0 = if sf == F32 {
        (slots[0] & 1) | (slots[0] >> 1) << 7
    } else {
        slots[0]
    };
    let w0 = a0
        | b0
        | dn << 21
        | slots[3] << 19
        | flag(i, Mods::SCALE, 18)
        | slots[1] << 16
        | slots[2] << 14
        | an
        | bn << 1
        | l0;
    let rpt = if i.repeat > 1 {
        (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    let w1 = 0x4000_0000
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | flag(i, Mods::F2, 20)
        | flag(i, Mods::END, 18)
        | a1
        | b1
        | rpt
        | sf.code() << 9
        | df.code() << 6
        | mask << 2
        | db;
    Ok([w0, w1])
}

fn smp(i: &Inst) -> R<[u32; 2]> {
    let mods = Mods::SKIPINV
        .with(Mods::F2)
        .with(Mods::NOSCHED)
        .with(Mods::F32)
        .with(Mods::F16)
        .with(Mods::DATA)
        .with(Mods::INFO)
        .with(Mods::MINPACK);
    only(i, mods, Preds::Long, 4)?;
    let (dims, mode) = i.op.sample().unwrap();
    // The level-of-detail operand, if the form has one, is source 2; without, source 2 holds
    // an immediate 0.
    let (d, c, s) = (&i.args[0], &i.args[1], &i.args[2]);
    let (lod, drc) = match mode {
        SampleMode::Auto => (None, &i.args[3]),
        _ => (Some(&i.args[3]), &i.args[4]),
    };
    if d.mask > 1 {
        return at(0, err("no mask on a sample"));
    }
    at(1, plain(c))?;
    at(2, plain(s))?;
    let dn = at(0, number(d, 7, false))?;
    let db = match d.bank {
        Bank::Temp => 0,
        Bank::Primary => 1 << 7,
        _ => return at(0, err("destination: a temporary or a primary attribute")),
    };
    let cn = at(1, number(c, 7, true))?;
    let cb = match c.bank {
        Bank::Temp => 0,
        Bank::Primary => 1 << 2,
        Bank::Output => 1 << 18,
        Bank::Secondary => 1 << 18 | 1 << 2,
        _ => return at(1, err("source bank not encodable")),
    };
    let cf = match c.format {
        Format::F32 => 0,
        Format::F16 => 1 << 3,
        Format::C10 => 1 << 4,
        _ => return at(1, err("coordinates: f32, f16 or c10")),
    };
    let sn = at(2, number(s, 7, true))?;
    let (s0, s1) = at(2, slot1(s, true))?;
    let (ln, (l0, l1)) = match lod {
        Some(l) => {
            at(3, plain(l))?;
            (at(3, number(l, 7, true))?, at(3, slot2(l, true))?)
        }
        None => (0, slot2(&Operand::imm(0), true)?),
    };
    let drc_arg = if lod.is_some() { 4 } else { 3 };
    if drc.bank != Bank::Drc || drc.num > 1 {
        return at(drc_arg, err("drc0 or drc1"));
    }
    let format = match (i.mods.has(Mods::F32), i.mods.has(Mods::F16)) {
        (false, false) => 0,
        (false, true) => 2,
        (true, false) => 3,
        _ => return err("one format: .f32 or .f16"),
    };
    let mode = match mode {
        SampleMode::Auto => 0,
        SampleMode::Bias => 1,
        SampleMode::Replace => 2,
        SampleMode::Gradient => 3,
    };
    let rpt = if i.repeat > 0 {
        1 << 21 | (i.repeat as u32 - 1) << 12
    } else {
        0
    };
    let w0 = s0 | l0 | dn << 21 | cn << 14 | sn << 7 | ln;
    let w1 = 0xE000_0000
        | pred(i.pred, Preds::Long)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::NOSCHED, 22)
        | flag(i, Mods::F2, 20)
        | flag(i, Mods::MINPACK, 19)
        | rpt
        | s1
        | l1
        | format << 14
        | (dims - 1) << 10
        | mode << 8
        | flag(i, Mods::INFO, 6)
        | flag(i, Mods::DATA, 5)
        | cf
        | db
        | cb
        | drc.num;
    Ok([w0, w1])
}

// ---------------------------------------------------------------------------------------
// Dual issue
// ---------------------------------------------------------------------------------------

/// Where a dual-issue pair's source is read from (`DUALISSUEVECTOR_SRCSLOT_*`): one of the
/// three internal register slots, or the unified store (the usual banks), one source at most.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Slot {
    Gpi0,
    Gpi1,
    Gpi2,
    Us,
}

pub(crate) use Slot::{Gpi0, Gpi1, Gpi2, Us};

type Slots = Option<&'static [Slot]>;

/// `g_aapeDualIssueVectorPrimaryMap`: the first operation's sources' slots, by its source
/// count − 1 and the source configuration.
pub(crate) const PRIMARY: [[Slots; 4]; 3] = [
    [Some(&[Us]), Some(&[Gpi0]), Some(&[Gpi1]), Some(&[Gpi2])],
    [Some(&[Us, Gpi1]), Some(&[Gpi0, Us]), Some(&[Gpi0, Gpi1]), None],
    [
        Some(&[Us, Gpi1, Gpi2]),
        Some(&[Gpi0, Us, Gpi2]),
        Some(&[Gpi0, Gpi1, Us]),
        Some(&[Gpi0, Gpi1, Gpi2]),
    ],
];

/// `g_aaapeDualIssueVectorSecondaryMap`: the second's, by the first's source count − 1, the
/// second's − 1 and the configuration.
pub(crate) const SECONDARY: [[[Slots; 4]; 3]; 3] = [
    [
        [Some(&[Gpi0]), Some(&[Us]), Some(&[Us]), Some(&[Us])],
        [Some(&[Gpi0, Gpi1]), Some(&[Us, Gpi1]), Some(&[Gpi0, Us]), Some(&[Gpi1, Us])],
        [
            Some(&[Gpi0, Gpi1, Gpi2]),
            Some(&[Us, Gpi1, Gpi2]),
            Some(&[Gpi0, Us, Gpi2]),
            Some(&[Gpi0, Us, Gpi1]),
        ],
    ],
    [
        [Some(&[Gpi0]), Some(&[Gpi1]), Some(&[Us]), None],
        [Some(&[Gpi0, Gpi2]), Some(&[Gpi1, Gpi2]), Some(&[Gpi2, Us]), None],
        [None, None, None, None],
    ],
    [
        [Some(&[Gpi0]), Some(&[Gpi1]), Some(&[Gpi2]), Some(&[Us])],
        [None, None, None, None],
        [None, None, None, None],
    ],
];

/// `g_aabValidVectorDualIssue`: which pairs there are. Rows: the first operation, in
/// [`DualOp::first`] order (vmad3 vdp3 vmul3 vadd3 vssq3 vmov3, the same four-lane, frsq frcp
/// fmad fadd fmul fsubflr fexp flog); columns: the second (vdp vmul vadd vssq vmov frsq frcp
/// fmad fadd fmul fsubflr fexp flog).
const VALID: [&[u8; 13]; 20] = [
    b"....+++....++",
    b"....+++.+++++",
    b"..+.+++.+++++",
    b".+.++++.+++++",
    b"..+.+++++++++",
    b"++++.++++++++",
    b"....+++....++",
    b"....+++.+.+++",
    b"..+.+++.+.+++",
    b".+..+++....++",
    b"..+.+++.+.+++",
    b"++++.++++++++",
    b"+++++..++++..",
    b"+++++..++++..",
    b"...++++....++",
    b"+++++++.+++++",
    b"+++++++.+++++",
    b"+++++++.+++++",
    b"+++++..++++..",
    b"+++++..++++..",
];

/// The swizzles a pair's vector source takes, by code: four lanes, and three (the fourth
/// lane then any). With the extension bit (GPI1's, and the unified store's when the first
/// operation has one source) those of [`DUAL_EXT4`] and [`DUAL_EXT3`]
/// (`EncodeDualIssueVectorSwizzle`, enumerated through libusc).
pub(crate) const DUAL4: [Swizzle; 16] =
    swizzles(*b"xxxxyyyyzzzzwwwwxyzwyzwwxyzzxxyzxyxyxywzzxywzwzw0000hhhh11112222");
pub(crate) const DUAL3: [Swizzle; 16] =
    swizzles(*b"xxxxyyyxzzzxwwwxxyzxyzwxxxyxxyxxyyxxyyzxzxyxxzyx000xhhhx111x222x");
/// Code 11 has none (`xyzw` stands in: never matched, it is in [`DUAL4`]).
pub(crate) const DUAL_EXT4: [Swizzle; 16] =
    swizzles(*b"yzxwzwxyxzwyyywwwyzwwzwzxyzxzzwwxwzxyyyxyyyzxyzwyzxzxxyyxzwwxyz1");
/// Codes 0..10; code 6 has none (`xyzw` stands in: never matched, it is in [`DUAL3`]).
pub(crate) const DUAL_EXT3: [Swizzle; 11] =
    swizzles(*b"xyyxyxyxxxzxyxxxxy0xx10xxyzwyzxxzyxxzzyxxy1x");

/// What the encoding of a pair settles, which [`lower`](crate::useasm::lower) hands libusc
/// too: the mode (three lanes or four), the source configuration, and each operation's write
/// mask (a destination's default mask, 0, resolved).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DualPlan {
    pub vec3: bool,
    pub cfg: u32,
    pub masks: [u8; 2],
}

/// The operations of a pair, or why it is not one.
fn dual_ops(i: &Inst) -> R<(DualOp, DualOp, &Second)> {
    let s = i.second.as_ref().ok_or(Error {
        what: "not a pair",
        arg: None,
    })?;
    let a = i.op.dual().ok_or(Error {
        what: "not an operation of a dual-issue pair",
        arg: None,
    })?;
    let b = s.op.dual().ok_or(Error {
        what: "the second: not an operation of a dual-issue pair",
        arg: None,
    })?;
    Ok((a, b, s))
}

/// The mode, source configuration and masks of a pair (see [`DualPlan`]); for a pair this
/// assembler would not encode, its best guess (what libusc is then asked).
pub fn dual_plan(i: &Inst) -> DualPlan {
    dual_check(i).unwrap_or_else(|_| {
        let lanes = |o: Option<Op>| o.and_then(|o| o.dual()).map_or(0, |d| d.lanes);
        let ext = i.op.dual().is_some_and(|d| d.ext);
        let vec3 = lanes(Some(i.op)) == 3 || lanes(i.second.map(|s| s.op)) == 3 || ext;
        DualPlan {
            vec3,
            cfg: 0,
            masks: [i.args[0].mask, i.second.map_or(0, |s| s.args[0].mask)],
        }
    })
}

fn dual_check(i: &Inst) -> R<DualPlan> {
    let (a, b, s) = dual_ops(i)?;
    let column = b.second.ok_or(Error {
        what: "vmad cannot be the second of a pair",
        arg: None,
    })?;
    if VALID[a.first][column] != b'+' {
        return err("these two operations do not pair");
    }
    if a.lanes * b.lanes == 12 {
        return err("a pair's vector operations: three lanes both, or four");
    }
    // Three lanes if either has three, or the first is a scalar operation with the extension
    // bit (w1[22], which in four-lane mode is the internal destination's w).
    let vec3 = a.lanes == 3 || b.lanes == 3 || a.ext;
    if a.ext && (a.lanes == 4 || b.lanes == 4) {
        return err("fmad, fadd, fmul, fsubflr, fexp, flog first: not with four-lane operations");
    }
    // One destination is an internal register (the GPI writer); the other the unified store.
    let (d0, d1) = (&i.args[0], &s.args[0]);
    let first_internal = d0.bank == Bank::Internal;
    if !first_internal && d1.bank != Bank::Internal {
        return err("one of a pair writes an internal register");
    }
    let (us, us_op) = if first_internal { (d1, b) } else { (d0, a) };
    if us.bank == Bank::Internal {
        return err("one of a pair writes the unified store (r, o, pa)");
    }
    let us_mask = match (us_op.result, i.mods.has(Mods::F16)) {
        (false, false) => 1,
        (false, true) | (true, false) => 3,
        (true, true) => 0xF,
    };
    let full = if vec3 { 7 } else { 0xF };
    let resolve = |d: &Operand, internal: bool| -> R<u8> {
        match (internal, d.mask) {
            (true, 0) => Ok(full),
            (true, m) if m & !full != 0 => err("mask: x, y, z in a three-lane pair"),
            (false, 0) => Ok(us_mask),
            (false, m) if m != us_mask => {
                err("mask: the unified store's is x (xy for F16 or a vector result, xyzw both)")
            }
            (_, m) => Ok(m),
        }
    };
    let masks = [
        at(0, resolve(d0, first_internal))?,
        at(a.sources + 1, resolve(d1, !first_internal))?,
    ];
    // The source configuration: the first whose slots the sources fit (the unified store
    // slot not an internal register, the others internal registers).
    let fits = |slots: &[Slot], srcs: &[Operand]| {
        slots
            .iter()
            .zip(srcs)
            .all(|(&slot, o)| (slot == Us) != (o.bank == Bank::Internal))
    };
    let p = &PRIMARY[a.sources - 1];
    let q = &SECONDARY[a.sources - 1][b.sources - 1];
    let cfg = (0..4)
        .find(|&c| match (p[c], q[c]) {
            (Some(p), Some(q)) => {
                fits(p, &i.args[1..=a.sources]) && fits(q, &s.args[1..=b.sources])
            }
            _ => false,
        })
        .ok_or(Error {
            what: "no source configuration takes these sources (one from r, o, pa or sa)",
            arg: None,
        })?;
    Ok(DualPlan {
        vec3,
        cfg: cfg as u32,
        masks,
    })
}

/// The encoding of one of a pair's sources in its slot (`EncodeDualIssueVectorSource`,
/// `EncodeDualIssueSourceModifier`, `EncodeDualIssueVectorSwizzle`).
fn dual_source(o: &Operand, slot: Slot, vector: bool, vec3: bool, src2_used: bool) -> R<[u32; 2]> {
    let mut w = [0u32; 2];
    if o.inv || o.half != Half::Whole || o.format != Format::F32 {
        return err("no such modifier here");
    }
    if !vector && o.swizzle != Swizzle::XYZW || vector && o.comp != 0 {
        return err("a vector operation's sources take swizzles, a scalar one's a component");
    }
    // Modifiers: negate on GPI1 and the unified store; absolute value on the unified store
    // when the first operation has one source.
    match slot {
        Gpi1 if o.abs => return err("no absolute value on this source"),
        Gpi1 => w[1] |= (o.neg as u32) << 26,
        Us if o.abs && src2_used => return err("no absolute value on this source here"),
        Us => {
            w[1] |= (o.neg as u32) << 15;
            w[0] |= (o.abs as u32) << 14;
        }
        _ if o.neg || o.abs => return err("no modifier on this source"),
        _ => {}
    }
    // The register.
    match slot {
        Us => {
            // A vector: a register pair, r0..r124 in every bank (`0x7c`, libusc's limit).
            let n = if !vector {
                number(o, 7, false)?
            } else if o.num & 1 != 0 {
                return err("register pair: an even number is wanted");
            } else if o.num > 124 {
                return err("register number out of range");
            } else {
                o.num >> 1
            };
            let bank = match o.bank {
                Bank::Temp => 0,
                Bank::Output => 1,
                Bank::Primary => 2,
                Bank::Secondary => 3,
                _ => return err("the unified store source: r, o, pa or sa"),
            };
            w[0] |= n | bank << 30;
        }
        _ if o.num > 2 => return err("internal registers: i0..i2"),
        Gpi0 => w[0] |= o.num << 10,
        Gpi1 => w[0] |= o.num << 12,
        _ if src2_used => w[0] |= o.num << 14,
        _ if o.num != 2 => return err("this slot reads i2 (the first operation has one source)"),
        _ => {}
    }
    // The swizzle (or the component).
    if slot == Gpi2 {
        let identity = if vec3 {
            o.swizzle.0 & 0x1FF == Swizzle::XYZW.0 & 0x1FF
        } else {
            o.swizzle == Swizzle::XYZW
        };
        if vector && !identity || !vector && o.comp != 0 {
            return err("this slot reads its register as it is (xyzw, or x)");
        }
        return Ok(w);
    }
    let ext_ok = match slot {
        Gpi0 => false,
        Gpi1 => true,
        _ => !src2_used,
    };
    let (code, ext) = if !vector {
        (o.comp as u32, false)
    } else {
        let same = |t: &Swizzle| {
            if vec3 {
                t.0 & 0x1FF == o.swizzle.0 & 0x1FF
            } else {
                *t == o.swizzle
            }
        };
        let (base, extended): (&[Swizzle], &[Swizzle]) = if vec3 {
            (&DUAL3, &DUAL_EXT3)
        } else {
            (&DUAL4, &DUAL_EXT4)
        };
        match base.iter().position(same) {
            Some(c) => (c as u32, false),
            None => match extended.iter().position(same) {
                Some(c) if ext_ok => (c as u32, true),
                _ => return err("swizzle not encodable on this source"),
            },
        }
    };
    match slot {
        Gpi0 => w[1] |= code << 6,
        Gpi1 => w[1] |= code << 2 | (ext as u32) << 20,
        _ => {
            w[1] |= code << 16;
            w[0] |= (ext as u32) << 15;
        }
    }
    Ok(w)
}

/// A dual-issue pair (`EncodeDualIssueVectorInstruction`).
fn dual(i: &Inst) -> R<[u32; 2]> {
    only(
        i,
        Mods::SKIPINV.with(Mods::NOSCHED).with(Mods::F16),
        Preds::Short,
        0,
    )?;
    let plan = dual_check(i)?;
    let (a, b, s) = dual_ops(i)?;
    let first_internal = i.args[0].bank == Bank::Internal;
    let (gpi, us, us_op, us_arg) = if first_internal {
        (&i.args[0], &s.args[0], b, a.sources + 1)
    } else {
        (&s.args[0], &i.args[0], a, 0)
    };
    let gpi_arg = if first_internal { 0 } else { a.sources + 1 };
    let gpi_mask = plan.masks[!first_internal as usize] as u32;
    let mut w0 = plan.cfg << 16 | b.code << 18;
    let mut w1 = if plan.vec3 { 0x2000_0000 } else { 0x2800_0000 }
        | pred(i.pred, Preds::Short)? << 24
        | flag(i, Mods::SKIPINV, 23)
        | flag(i, Mods::F16, 21)
        | (a.ext as u32) << 22
        | (b.ext as u32) << 11
        | a.code << 12
        | (!first_internal as u32) << 10;
    // The internal destination: its number, its mask (w at w1[22], four lanes only).
    if gpi.num > 2 {
        return at(gpi_arg, err("internal registers: i0..i2"));
    }
    w0 |= gpi.num << 28 | (gpi_mask & 7) << 7;
    w1 |= (gpi_mask >> 3) << 22;
    // The unified store destination: a register pair for a vector result.
    let n = at(
        us_arg,
        if us_op.result {
            number(us, 7, true)
        } else {
            number(us, 7, false)
        },
    )?;
    w0 |= n << 21;
    w1 |= match us.bank {
        Bank::Temp => 0,
        Bank::Output => 1,
        Bank::Primary => 2,
        _ => return at(us_arg, err("the unified store destination: r, o or pa")),
    };
    // The sources.
    let p = PRIMARY[a.sources - 1][plan.cfg as usize].unwrap_or(&[]);
    let q = SECONDARY[a.sources - 1][b.sources - 1][plan.cfg as usize].unwrap_or(&[]);
    let src2_used = a.sources > 1;
    for (k, (o, &slot)) in i.args[1..=a.sources].iter().zip(p).enumerate() {
        let w = at(k + 1, dual_source(o, slot, a.vector, plan.vec3, src2_used))?;
        w0 |= w[0];
        w1 |= w[1];
    }
    for (k, (o, &slot)) in s.args[1..=b.sources].iter().zip(q).enumerate() {
        let w = at(
            a.sources + 2 + k,
            dual_source(o, slot, b.vector, plan.vec3, src2_used),
        )?;
        w0 |= w[0];
        w1 |= w[1];
    }
    Ok([w0, w1])
}
