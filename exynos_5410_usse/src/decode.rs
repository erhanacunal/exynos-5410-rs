//! Machine words to instructions: the disassembler.
//!
//! Each family's fields are read back from where [`encode`] puts them, by the same tables
//! (the swizzles, the dual-issue slot maps), and the result is checked by encoding it again:
//! [`decode`] gives an instruction only if [`encode`] turns it back into the very same words.
//! So it never guesses: words outside what the assembler covers (a field it does not know, a
//! form it does not write, or what no instruction encodes to) are an error, not a wrong text.
//! Where several texts give the same words (`vmad`'s `-a` and `-b`, `mov` and `or d, a, #0`,
//! a pair's default masks) it picks one: what [`encode`] takes and prints the shortest.
//!
//! [`nearest`] is looser, for words written by other hands (`libGLESv2`'s hand-written
//! programs set bits libusc never does, in fields the instruction does not use): the
//! instruction whose words differ from them in the fewest bits, and those bits. It is a reading
//! aid, not a decoding: the bits it names may matter.

use core::fmt;

use crate::encode::{
    DUAL_EXT3, DUAL_EXT4, DUAL3, DUAL4, Error, Gpi0, Gpi1, Gpi2, PRIMARY, SECONDARY, Slot, Us,
    VEC2_B, VMAD_A, VMAD_B, VMAD_C, VMOV_FORMATS, encode,
};
use crate::isa::{
    Bank, Chan, Cond, Format, Half, Inst, MAX_ARGS, Mods, Op, Operand, PackFormat, Pred, Second,
    Swizzle, Test,
};
use crate::text::fmt_inst;

/// The instruction that encodes to `w`, or why there is none this assembler knows.
pub fn decode(w: [u32; 2]) -> Result<Inst, Error> {
    match nearest(w) {
        Some((i, [0, 0])) => Ok(i),
        _ => Err(Error {
            what: "not an instruction this assembler encodes",
            arg: None,
        }),
    }
}

/// The instruction whose words differ from `w` in the fewest bits, read by the fields of
/// `w`'s family (its opcode), and the bits that differ (`[0, 0]`: it encodes to `w`, as
/// [`decode`] gives it). None if `w`'s opcode is no family's, or its fields make no
/// instruction (a bank, a format, an operation that does not exist).
pub fn nearest(w: [u32; 2]) -> Option<(Inst, [u32; 2])> {
    let [w0, w1] = w;
    type Family = fn(u32, u32) -> Option<Inst>;
    // The candidates by opcode (w1[31:27]), the preferred form first.
    let families: &[Family] = match w1 >> 27 {
        0b00000 => &[vmad],
        0b00001 => &[vec2],
        0b00100 | 0b00101 => &[dual],
        0b00110 => &[vcomplex],
        0b00111 => &[vmov],
        0b01000 => &[vpck],
        0b01001 => &[vtest],
        0b01010 => &[mov, bitwise],
        0b01011..=0b01101 => &[bitwise],
        0b10100 => &[int16, ima16],
        0b10101 => &[imae],
        0b11100 => &[smp],
        0b11111 => &[limm, branch, wdf, phas, phasimm, emit],
        _ => &[],
    };
    let mut best: Option<(Inst, [u32; 2])> = None;
    for i in families.iter().filter_map(|f| f(w0, w1)).filter(printable) {
        let Ok(e) = encode(&i) else { continue };
        let d = [e[0] ^ w0, e[1] ^ w1];
        let ones = |d: &[u32; 2]| d[0].count_ones() + d[1].count_ones();
        // The first of the fewest: the preferred form.
        if best.as_ref().is_none_or(|(_, b)| ones(&d) < ones(b)) {
            best = Some((i, d));
        }
    }
    best
}

/// Whether the text shows all of it: an immediate has no `-` or `|..|`.
fn printable(i: &Inst) -> bool {
    let second = i.second.as_ref().map_or(&[][..], |s| s.operands());
    i.operands()
        .iter()
        .chain(second)
        .all(|o| o.bank != Bank::Imm || !(o.neg || o.abs))
}

fn bits(w: u32, hi: u32, lo: u32) -> u32 {
    w >> lo & (u32::MAX >> (31 - (hi - lo)))
}

fn bit(w: u32, b: u32) -> bool {
    w >> b & 1 != 0
}

/// The modifiers whose bits are set, of (modifier, word, bit).
fn mods(w: [u32; 2], flags: &[(Mods, usize, u32)]) -> Mods {
    flags
        .iter()
        .filter(|&&(_, k, b)| bit(w[k], b))
        .fold(Mods(0), |m, &(f, _, _)| m.with(f))
}

const SKIPINV: (Mods, usize, u32) = (Mods::SKIPINV, 1, 23);
const F2: (Mods, usize, u32) = (Mods::F2, 1, 20);
const END: (Mods, usize, u32) = (Mods::END, 1, 18);

/// A repeat count's field (count − 1; 0 for none).
fn repeat(field: u32) -> u8 {
    if field == 0 { 0 } else { field as u8 + 1 }
}

/// The predicate encodings (see `encode::Preds`).
fn long(code: u32) -> Pred {
    use Pred::*;
    [None, P0, P1, P2, P3, NotP0, NotP1, Pn][code as usize & 7]
}

fn vector_pred(code: u32) -> Pred {
    use Pred::*;
    [None, P0, P1, P2, NotP0, NotP1, NotP2, Pn][code as usize & 7]
}

fn short(code: u32) -> Pred {
    use Pred::*;
    [None, P0, NotP0, Pn][code as usize & 3]
}

fn int_pred(code: u32) -> Pred {
    use Pred::*;
    [None, P0, P1, NotP0][code as usize & 3]
}

/// A destination in the usual banks (w1[1:0], w1[19] the secondary attributes).
fn dest(n: u32, w1: u32) -> Option<Operand> {
    let bank = match (bit(w1, 19), w1 & 3) {
        (true, 0) => Bank::Secondary,
        (false, 0) => Bank::Temp,
        (false, 1) => Bank::Output,
        (false, 2) => Bank::Primary,
        _ => return None,
    };
    Some(Operand::new(bank, n))
}

/// A source of slot 1 or 2: the two-bit bank and the extended bit; `pair`: the field holds a
/// register pair's number halved (constants and immediates as they are).
fn source(n: u32, bank: u32, ext: bool, pair: bool) -> Option<Operand> {
    let bank = match (ext, bank) {
        (false, 0) => Bank::Temp,
        (false, 1) => Bank::Output,
        (false, 2) => Bank::Primary,
        (false, 3) => Bank::Secondary,
        (true, 1) => Bank::Const,
        (true, 2) => Bank::Imm,
        _ => return None,
    };
    let n = if pair && !matches!(bank, Bank::Const | Bank::Imm) {
        n << 1
    } else {
        n
    };
    Some(Operand::new(bank, n))
}

fn slot1(w0: u32, w1: u32, n: u32, pair: bool) -> Option<Operand> {
    source(n, bits(w0, 31, 30), bit(w1, 17), pair)
}

fn slot2(w0: u32, w1: u32, n: u32, pair: bool) -> Option<Operand> {
    source(n, bits(w0, 29, 28), bit(w1, 16), pair)
}

fn inst(op: Op, args: &[Operand], pred: Pred, m: Mods, rpt: u8) -> Inst {
    Inst::new(op, args).pred(pred).with(m).rpt(rpt)
}

fn mov(w0: u32, w1: u32) -> Option<Inst> {
    let d = dest(bits(w0, 27, 21), w1)?;
    let s = slot1(w0, w1, bits(w0, 13, 7), false)?;
    let m = mods([w0, w1], &[SKIPINV, (Mods::NOSCHED, 1, 22), F2, END]);
    Some(inst(Op::Mov, &[d, s], long(bits(w1, 26, 24)), m, repeat(bits(w1, 15, 12))))
}

fn bitwise(w0: u32, w1: u32) -> Option<Inst> {
    let op = match (w1 >> 27, bit(w1, 3)) {
        (0b01010, false) => Op::And,
        (0b01010, true) => Op::Or,
        (0b01011, false) => Op::Xor,
        (0b01100, false) => Op::Shl,
        (0b01100, true) => Op::Rol,
        (0b01101, false) => Op::Shr,
        (0b01101, true) => Op::Asr,
        _ => return None,
    };
    let d = dest(bits(w0, 27, 21), w1)?;
    let a = slot1(w0, w1, bits(w0, 13, 7), false)?;
    // An immediate: 16 bits (6:0 at w0[6:0], 13:7 at w0[20:14], 15:14 at w1[5:4]), rotated.
    let mut b = if bits(w0, 29, 28) == 2 && bit(w1, 16) {
        let v = bits(w0, 6, 0) | bits(w0, 20, 14) << 7 | bits(w1, 5, 4) << 14;
        Operand::imm(v.rotate_left(bits(w1, 10, 6)))
    } else {
        slot2(w0, w1, bits(w0, 6, 0), false)?
    };
    b.inv = bit(w1, 11);
    let m = mods([w0, w1], &[SKIPINV, (Mods::NOSCHED, 1, 22), F2, END]);
    Some(inst(op, &[d, a, b], long(bits(w1, 26, 24)), m, repeat(bits(w1, 15, 12))))
}

fn limm(w0: u32, w1: u32) -> Option<Inst> {
    let v = bits(w0, 20, 0) | bits(w1, 8, 4) << 21 | bits(w1, 15, 12) << 26 | bits(w1, 17, 16) << 30;
    let d = dest(bits(w0, 27, 21), w1)?;
    let m = mods([w0, w1], &[SKIPINV, (Mods::NOSCHED, 1, 22), END]);
    Some(inst(Op::Limm, &[d, Operand::imm(v)], long(bits(w1, 11, 9)), m, 0))
}

fn vmad(w0: u32, w1: u32) -> Option<Inst> {
    let d = dest(bits(w0, 27, 22) << 1, w1)?.mask(bits(w1, 8, 7) as u8);
    let a_bank = if bit(w1, 2) { Bank::Primary } else { Bank::Temp };
    let mut a = Operand::new(a_bank, bits(w0, 17, 12) << 1);
    a.swizzle = VMAD_A[(bits(w0, 19, 18) | (bit(w1, 21) as u32) << 2) as usize];
    a.neg = bit(w1, 5);
    a.abs = bit(w1, 18);
    let mut b = slot1(w0, w1, bits(w0, 11, 6), true)?;
    b.swizzle = VMAD_B[(bits(w0, 21, 20) | (bit(w1, 12) as u32) << 2) as usize];
    b.abs = bit(w1, 6);
    let mut c = slot2(w0, w1, bits(w0, 5, 0), true)?;
    c.swizzle = VMAD_C[bits(w1, 15, 13) as usize];
    c.abs = bit(w1, 4);
    c.neg = bit(w1, 3);
    let m = mods([w0, w1], &[SKIPINV, F2, (Mods::NOSCHED, 1, 11)]);
    Some(inst(Op::Vmad, &[d, a, b, c], short(bits(w1, 25, 24)), m, 0))
}

fn vec2(w0: u32, w1: u32) -> Option<Inst> {
    use Op::*;
    let op = [Vmul, Vadd, Vfrc, Vdsx, Vdsy, Vmin, Vmax, Vdp][bits(w0, 14, 12) as usize];
    let d = dest(bits(w0, 27, 22) << 1, w1)?.mask(bits(w1, 8, 7) as u8);
    let mut a = slot1(w0, w1, bits(w0, 11, 6), true)?;
    a.swizzle = Swizzle::new([
        bits(w0, 17, 15) as u8,
        bits(w0, 20, 18) as u8,
        (bits(w0, 21, 21) | bits(w1, 3, 2) << 1) as u8,
        (bits(w1, 18, 18) | bits(w1, 22, 21) << 1) as u8,
    ]);
    a.neg = bit(w1, 5);
    a.abs = bit(w1, 6);
    let mut b = slot2(w0, w1, bits(w0, 5, 0), true)?;
    b.swizzle = VEC2_B[bits(w1, 15, 12) as usize];
    b.abs = bit(w1, 4);
    // vmul's product sign: on b where a is an immediate.
    if op == Vmul && a.bank == Bank::Imm && a.neg {
        (a.neg, b.neg) = (false, true);
    }
    let m = mods([w0, w1], &[SKIPINV, F2, (Mods::NOSCHED, 1, 11)]);
    Some(inst(op, &[d, a, b], vector_pred(bits(w1, 26, 24)), m, 0))
}

fn vtest(w0: u32, w1: u32) -> Option<Inst> {
    let (op, b_neg) = match bits(w0, 17, 14) {
        2 => (Op::Vadd, false),
        0xE => (Op::Vadd, true),
        3 => (Op::Vfrc, false),
        8 => (Op::Vdp, false),
        9 => (Op::Vmin, false),
        0xA => (Op::Vmax, false),
        0xB => (Op::Vdsx, false),
        0xC => (Op::Vdsy, false),
        0xD => (Op::Vmul, false),
        _ => return None,
    };
    let d = if bit(w0, 20) {
        dest(bits(w0, 27, 21) << 1, w1)?
    } else {
        Operand::discard()
    }
    .mask(1);
    let p = Operand::p(bits(w1, 3, 2));
    let mut a = slot1(w0, w1, bits(w0, 13, 7), true)?;
    a.neg = bit(w1, 18);
    let mut b = slot2(w0, w1, bits(w0, 6, 0), true)?;
    b.neg = b_neg;
    if bit(w1, 14) {
        b.swizzle = Swizzle::XXXX;
    }
    let parts = (bits(w1, 11, 10), bits(w1, 9, 8), bit(w1, 7));
    let cond = Cond::ALL.into_iter().find(|c| c.parts() == parts)?;
    let chan = match bits(w1, 6, 4) {
        6 => Chan::PerChan,
        c => Chan::ALL.into_iter().find(|x| x.useasm() == c)?,
    };
    let mut i = Inst::new_test(op, Test { cond, chan }, &[d, p, a, b]);
    i.pred = long(bits(w1, 26, 24));
    i.mods = mods([w0, w1], &[SKIPINV, (Mods::NOSCHED, 1, 22), F2]);
    i.repeat = repeat(bits(w1, 13, 12));
    Some(i)
}

fn vcomplex(w0: u32, w1: u32) -> Option<Inst> {
    use Op::*;
    let op = [Vrcp, Vrsq, Vlog, Vexp][bits(w1, 10, 9) as usize];
    let d = dest(bits(w0, 27, 21) << 1, w1)?.mask(bits(w0, 1, 0) as u8);
    let mut s = slot1(w0, w1, bits(w0, 13, 7), true)?.comp(bits(w1, 4, 3) as u8);
    s.neg = bit(w1, 5);
    s.abs = bit(w1, 6);
    let m = mods([w0, w1], &[SKIPINV, F2, END, (Mods::NOSCHED, 1, 11)]);
    Some(inst(op, &[d, s], long(bits(w1, 26, 24)), m, repeat(bits(w1, 15, 12))))
}

fn vmov(w0: u32, w1: u32) -> Option<Inst> {
    let fmt = bits(w1, 10, 8);
    let format = *VMOV_FORMATS.get(fmt as usize)?;
    let mask = match (fmt, bits(w0, 27, 24)) {
        (0..=3, _) => 0xF,
        (4, 1) => 0x3,
        (4, 4) => 0xC,
        (4, _) => 0xF,
        (_, m) => m as u8,
    };
    let pair = (fmt >= 3) as u32;
    let d = dest(bits(w0, 23, 18) << pair, w1)?.mask(mask);
    let swizzle = VEC2_B[bits(w1, 6, 3) as usize];
    let a = slot1(w0, w1, bits(w0, 11, 6), pair != 0)?;
    let m = mods(
        [w0, w1],
        &[SKIPINV, F2, END, (Mods::NOSCHED, 1, 11)],
    )
    .with(format);
    let (p, r) = (long(bits(w1, 26, 24)), repeat(bits(w1, 13, 12)));
    let op = match bits(w1, 15, 14) {
        0 => return Some(inst(Op::Vmov, &[d, a.swz(swizzle)], p, m, r)),
        1 => Op::Vmovc,
        2 => Op::Vmovcu8,
        _ => return None,
    };
    let t_bank = if bit(w1, 2) { Bank::Primary } else { Bank::Temp };
    let t = Operand::new(t_bank, bits(w0, 17, 12) << pair).comp(if bit(w1, 21) { 2 } else { 0 });
    let b = slot2(w0, w1, bits(w0, 5, 0), pair != 0)?;
    let cond = match (bit(w1, 22), bit(w1, 7)) {
        (false, false) => Cond::Eq,
        (false, true) => Cond::Ne,
        (true, false) => Cond::Lt,
        (true, true) => Cond::Le,
    };
    let sw = Operand::new(Bank::Swizzle, swizzle.0 as u32);
    let mut i = inst(op, &[d, t, a, b, sw], p, m, r);
    i.test = Some(Test { cond, chan: Chan::C0 });
    Some(i)
}

fn vpck(w0: u32, w1: u32) -> Option<Inst> {
    use PackFormat::*;
    let format = |c: u32| [U8, S8, O8, U16, S16, F16, F32, C10][c as usize];
    let (df, sf) = (format(bits(w1, 8, 6)), format(bits(w1, 11, 9)));
    if !PackFormat::PAIRS.contains(&(df, sf)) {
        return None;
    }
    let mask = bits(w1, 5, 2);
    let d = dest(bits(w0, 27, 21), w1)?.mask(mask as u8);
    let a = if matches!(sf, F16 | F32 | C10) {
        slot1(w0, w1, bits(w0, 13, 8), true)?
    } else {
        slot1(w0, w1, bits(w0, 13, 7), false)?
    };
    // The selects' slots, and which lane each fills (as `encode::vpck` places them).
    let slots = [
        if sf == F32 {
            bits(w0, 0, 0) | bits(w0, 7, 7) << 1
        } else {
            bits(w0, 1, 0)
        },
        bits(w0, 17, 16),
        bits(w0, 15, 14),
        bits(w0, 20, 19),
    ];
    let scale = bit(w0, 18);
    let integer = if df.is_float() { sf } else { df };
    let sparse = (df.is_float() && sf.is_float())
        || (df.is_float() != sf.is_float() && (integer == C10 || (integer == U8 && scale)));
    let mut sel = [0u8; 4];
    let mut k = 0;
    for (ch, s) in sel.iter_mut().enumerate() {
        if mask >> ch & 1 != 0 {
            *s = slots[if sparse { ch } else { k }] as u8;
            k += 1;
        }
    }
    let sw = Operand::new(Bank::Swizzle, Swizzle::new(sel).0 as u32);
    let m = mods(
        [w0, w1],
        &[SKIPINV, (Mods::NOSCHED, 1, 22), F2, END, (Mods::SCALE, 0, 18)],
    );
    let (p, r) = (long(bits(w1, 26, 24)), repeat(bits(w1, 15, 12)));
    Some(if sf == F32 {
        let b = slot2(w0, w1, bits(w0, 6, 1), true)?;
        inst(Op::Vpck(df, sf), &[d, a, b, sw], p, m, r)
    } else {
        inst(Op::Vpck(df, sf), &[d, a, sw], p, m, r)
    })
}

fn smp(w0: u32, w1: u32) -> Option<Inst> {
    use Op::*;
    let ops = [
        [Smp1d, Smp1dbias, Smp1dreplace, Smp1dgrad],
        [Smp2d, Smp2dbias, Smp2dreplace, Smp2dgrad],
        [Smp3d, Smp3dbias, Smp3dreplace, Smp3dgrad],
    ];
    let op = *ops.get(bits(w1, 11, 10) as usize)?.get(bits(w1, 9, 8) as usize)?;
    let d_bank = if bit(w1, 7) { Bank::Primary } else { Bank::Temp };
    let d = Operand::new(d_bank, bits(w0, 27, 21));
    let c_bank = match (bit(w1, 18), bit(w1, 2)) {
        (false, false) => Bank::Temp,
        (false, true) => Bank::Primary,
        (true, false) => Bank::Output,
        (true, true) => Bank::Secondary,
    };
    let format = match bits(w1, 4, 3) {
        0 => Format::F32,
        1 => Format::F16,
        2 => Format::C10,
        _ => return None,
    };
    let c = Operand::new(c_bank, bits(w0, 20, 14) << 1).format(format);
    let s = slot1(w0, w1, bits(w0, 13, 7), true)?;
    let drc = Operand::new(Bank::Drc, w1 & 1);
    let mut m = mods(
        [w0, w1],
        &[
            SKIPINV,
            (Mods::NOSCHED, 1, 22),
            F2,
            (Mods::MINPACK, 1, 19),
            (Mods::INFO, 1, 6),
            (Mods::DATA, 1, 5),
        ],
    );
    m = m.with(match bits(w1, 15, 14) {
        0 => Mods(0),
        2 => Mods::F16,
        3 => Mods::F32,
        _ => return None,
    });
    let r = if bit(w1, 21) { bits(w1, 13, 12) as u8 + 1 } else { 0 };
    let p = long(bits(w1, 26, 24));
    Some(if op.sample()?.1 == crate::isa::SampleMode::Auto {
        inst(op, &[d, c, s, drc], p, m, r)
    } else {
        let lod = slot2(w0, w1, bits(w0, 6, 0), true)?;
        inst(op, &[d, c, s, lod, drc], p, m, r)
    })
}

/// A 7-bit immediate, sign-extended if `signed`.
fn int_imm(mut o: Operand, signed: bool) -> Operand {
    if o.bank == Bank::Imm && signed {
        o.num = ((o.num << 25) as i32 >> 25) as u32;
    }
    o
}

/// `ima16`, though `-#n` (a negated immediate c) has no text.
fn ima16_any(w0: u32, w1: u32) -> Option<Inst> {
    let d = dest(bits(w0, 27, 21), w1)?;
    let a_bank = if bit(w1, 2) { Bank::Primary } else { Bank::Temp };
    let a = Operand::new(a_bank, bits(w0, 20, 14));
    // b's and c's formats (16 bits, or a byte: U8, S8, O8) and, of a register, its byte.
    let byte = |mut o: Operand, f: u32, hi: bool| {
        let mut o2 = int_imm(o, f != 1);
        if f != 0 {
            o2.format = Format::BYTES[f as usize - 1];
            if o.bank != Bank::Imm {
                o2.half = if hi { Half::Hi } else { Half::Lo };
            }
        }
        o = o2;
        o
    };
    let b = byte(slot1(w0, w1, bits(w0, 13, 7), false)?, bits(w1, 7, 6), bit(w1, 20));
    let mut c = byte(slot2(w0, w1, bits(w0, 6, 0), false)?, bits(w1, 9, 8), bit(w1, 5));
    c.neg = bit(w1, 21);
    let m = mods(
        [w0, w1],
        &[SKIPINV, (Mods::NOSCHED, 1, 22), END, (Mods::SIGNED, 1, 11)],
    );
    Some(inst(Op::Ima16, &[d, a, b, c], int_pred(bits(w1, 26, 25)), m, repeat(bits(w1, 14, 12))))
}

fn ima16(w0: u32, w1: u32) -> Option<Inst> {
    ima16_any(w0, w1).filter(|i| !(i.args[3].neg && i.args[3].bank == Bank::Imm))
}

/// `ima16` as one of its shorthands, where it is one: `iadd16` (b the immediate 1),
/// `isub16` (that, c negated), `imul16` (c the immediate 0).
fn int16(w0: u32, w1: u32) -> Option<Inst> {
    let mut i = ima16_any(w0, w1)?;
    let [d, a, b, c, _] = i.args;
    let signed = i.mods.has(Mods::SIGNED);
    let pick = |s: Op, u: Op| if signed { s } else { u };
    let (op, y) = if b == Operand::imm(1) {
        let mut y = c;
        y.neg = false;
        (if c.neg { pick(Op::Isub16, Op::Isubu16) } else { pick(Op::Iadd16, Op::Iaddu16) }, y)
    } else if c == Operand::imm(0) {
        (pick(Op::Imul16, Op::Imulu16), b)
    } else {
        return None;
    };
    i.op = op;
    i.mods = Mods(i.mods.0 & !Mods::SIGNED.0);
    i.args = [d, a, y, Operand::imm(0), Operand::imm(0)];
    Some(i)
}

fn imae(w0: u32, w1: u32) -> Option<Inst> {
    let signed = bit(w1, 11);
    let fmt = bits(w1, 7, 6);
    let half = |o: Operand, hi: bool| {
        if o.bank == Bank::Imm {
            o
        } else {
            o.half(if hi { Half::Hi } else { Half::Lo })
        }
    };
    let d = dest(bits(w0, 27, 21), w1)?;
    let a_bank = if bit(w1, 2) { Bank::Primary } else { Bank::Temp };
    let a = half(Operand::new(a_bank, bits(w0, 20, 14)), bit(w1, 24));
    let b = half(int_imm(slot1(w0, w1, bits(w0, 13, 7), false)?, signed), bit(w1, 21));
    let c = int_imm(slot2(w0, w1, bits(w0, 6, 0), false)?, true);
    let c = if fmt == 2 { c } else { half(c, bit(w1, 20)) };
    let mut m = mods(
        [w0, w1],
        &[
            SKIPINV,
            (Mods::NOSCHED, 1, 22),
            END,
            (Mods::SIGNED, 1, 11),
            (Mods::CIN, 1, 9),
            (Mods::COUT, 1, 8),
            (Mods::I1, 1, 15),
        ],
    );
    m = m.with(match fmt {
        0 => Mods(0),
        1 => Mods::S16,
        2 => Mods::U32,
        _ => return None,
    });
    Some(inst(Op::Imae, &[d, a, b, c], int_pred(bits(w1, 26, 25)), m, repeat(bits(w1, 14, 12))))
}

fn branch(w0: u32, w1: u32) -> Option<Inst> {
    let relative = bit(w1, 6);
    let t = bits(w0, 19, 0);
    let (op, t) = if relative {
        (Op::Br, ((t << 12) as i32 >> 12) as u32)
    } else {
        (Op::Ba, t)
    };
    let m = mods(
        [w0, w1],
        &[(Mods::NOSCHED, 1, 11), (Mods::ALLINST, 0, 20), (Mods::ANYINST, 0, 21)],
    );
    Some(inst(op, &[Operand::imm(t)], long(bits(w1, 26, 24)), m, 0))
}

fn wdf(w0: u32, w1: u32) -> Option<Inst> {
    let m = mods([w0, w1], &[(Mods::NOSCHED, 1, 11)]);
    Some(inst(Op::Wdf, &[Operand::new(Bank::Drc, w1 & 1)], Pred::None, m, 0))
}

fn phas(w0: u32, w1: u32) -> Option<Inst> {
    let args = [Operand::imm(bits(w0, 13, 7)), Operand::imm(bits(w0, 6, 0))];
    let m = mods([w0, w1], &[(Mods::NOSCHED, 1, 11), (Mods::END, 1, 19)]);
    Some(inst(Op::Phas, &args, Pred::None, m, 0))
}

fn phasimm(w0: u32, w1: u32) -> Option<Inst> {
    let args = [Operand::imm(w0), Operand::imm((w1 & 0xFF) << 2)];
    let rate = match bits(w1, 12, 11) {
        0 => Mods(0),
        1 => Mods::SELECTIVE,
        2 => Mods::SAMPLE,
        _ => return None,
    };
    let wait = match bits(w1, 10, 8) {
        0 => Mods(0),
        1 => Mods::WAITPT,
        2 => Mods::WAITVCULL,
        7 => Mods::WAITEND,
        _ => return None,
    };
    let m = mods([w0, w1], &[(Mods::END, 1, 19), (Mods::PERINST, 1, 13)]);
    Some(inst(Op::Phasimm, &args, Pred::None, m.with(rate).with(wait), 0))
}

fn emit(w0: u32, w1: u32) -> Option<Inst> {
    let (op, y) = if bit(w1, 12) {
        (Op::Emitvertex, bits(w0, 6, 0))
    } else {
        (Op::Emitstate, bits(w0, 13, 7))
    };
    let args = [Operand::imm(bits(w1, 1, 0)), Operand::imm(y)];
    let m = mods(
        [w0, w1],
        &[(Mods::NOSCHED, 1, 11), END, (Mods::FREEP, 0, 21)],
    );
    Some(inst(op, &args, Pred::None, m, 0))
}

/// The operation of a dual-issue pair with this code and extension bit, in this mode.
fn dual_op(code: u32, ext: bool, vec3: bool, second: bool) -> Option<Op> {
    Op::ALL.into_iter().find(|op| {
        op.dual().is_some_and(|d| {
            d.code == code
                && d.ext == ext
                && d.lanes != if vec3 { 4 } else { 3 }
                && (!second || d.second.is_some())
        })
    })
}

/// One of a pair's sources from its slot (the inverse of `encode::dual_source`).
fn dual_source(w0: u32, w1: u32, slot: Slot, vector: bool, vec3: bool, src2_used: bool) -> Option<Operand> {
    let (mut o, code, ext) = match slot {
        Us => {
            let bank = [Bank::Temp, Bank::Output, Bank::Primary, Bank::Secondary][bits(w0, 31, 30) as usize];
            let n = if vector { bits(w0, 5, 0) << 1 } else { bits(w0, 6, 0) };
            let mut o = Operand::new(bank, n);
            o.neg = bit(w1, 15);
            o.abs = !src2_used && bit(w0, 14);
            (o, bits(w1, 19, 16), !src2_used && bit(w0, 15))
        }
        Gpi0 => (Operand::new(Bank::Internal, bits(w0, 11, 10)), bits(w1, 9, 6), false),
        Gpi1 => {
            let mut o = Operand::new(Bank::Internal, bits(w0, 13, 12));
            o.neg = bit(w1, 26);
            (o, bits(w1, 5, 2), bit(w1, 20))
        }
        Gpi2 => {
            let n = if src2_used { bits(w0, 15, 14) } else { 2 };
            return Some(Operand::new(Bank::Internal, n));
        }
    };
    if !vector {
        if ext || code > 3 {
            return None;
        }
        return Some(o.comp(code as u8));
    }
    let table: &[Swizzle] = match (vec3, ext) {
        (false, false) => &DUAL4,
        (false, true) => &DUAL_EXT4,
        (true, false) => &DUAL3,
        (true, true) => &DUAL_EXT3,
    };
    let s = *table.get(code as usize)?;
    o.swizzle = if vec3 {
        // Three lanes: the fourth is any; w after x, y, z (no suffix), else the third again.
        let l = [s.lane(0), s.lane(1), s.lane(2)];
        Swizzle::new([l[0], l[1], l[2], if l == [0, 1, 2] { 3 } else { l[2] }])
    } else {
        s
    };
    Some(o)
}

fn dual(w0: u32, w1: u32) -> Option<Inst> {
    let vec3 = w1 >> 27 == 0b00100;
    // w1[22]: the first's extension bit in three-lane mode, else the internal register's w.
    let first = dual_op(bits(w1, 14, 12), vec3 && bit(w1, 22), vec3, false)?;
    let second = dual_op(bits(w0, 20, 18), bit(w1, 11), vec3, true)?;
    let (a, b) = (first.dual()?, second.dual()?);
    let first_internal = !bit(w1, 10);
    let full = if vec3 { 7 } else { 0xF };
    let gpi_mask = bits(w0, 9, 7) | if vec3 { 0 } else { bits(w1, 22, 22) << 3 };
    // Masks as the text leaves them: none where they are the pair's own.
    let gpi = Operand::new(Bank::Internal, bits(w0, 29, 28))
        .mask(if gpi_mask == full { 0 } else { gpi_mask as u8 });
    let us_op = if first_internal { b } else { a };
    let us_bank = match w1 & 3 {
        0 => Bank::Temp,
        1 => Bank::Output,
        2 => Bank::Primary,
        _ => return None,
    };
    let us = Operand::new(us_bank, bits(w0, 27, 21) << us_op.result as u32);
    let cfg = bits(w0, 17, 16) as usize;
    let p = PRIMARY[a.sources - 1][cfg]?;
    let q = SECONDARY[a.sources - 1][b.sources - 1][cfg]?;
    let src2_used = a.sources > 1;
    let mut args = [Operand::imm(0); MAX_ARGS];
    args[0] = if first_internal { gpi } else { us };
    for (k, &slot) in p.iter().enumerate() {
        args[k + 1] = dual_source(w0, w1, slot, a.vector, vec3, src2_used)?;
    }
    let mut sargs = [Operand::imm(0); 4];
    sargs[0] = if first_internal { us } else { gpi };
    for (k, &slot) in q.iter().enumerate() {
        sargs[k + 1] = dual_source(w0, w1, slot, b.vector, vec3, src2_used)?;
    }
    let mut i = inst(
        first,
        &args[..=a.sources],
        short(bits(w1, 25, 24)),
        mods([w0, w1], &[SKIPINV, (Mods::F16, 1, 21)]),
        0,
    );
    i.second = Some(Second { op: second, args: sargs });
    Some(i)
}

/// The most bits [`disassemble`]'s nearest instruction may be off by.
pub const NEAR_BITS: u32 = 16;

/// The most branch targets [`disassemble`] names with labels (the rest stay `#n`).
pub const MAX_TARGETS: usize = 64;

/// Writes a program's listing, one instruction a line, in the text [`crate::assemble`]
/// takes: the branches' targets inside the program as labels (`l5:`, the instruction's
/// index). Words that are no instruction this assembler encodes are written as
/// `.words 0x01234567, 0x89abcdef`, which assembles back to them, and where an instruction
/// is near them (at most [`NEAR_BITS`] bits off: [`nearest`]) it follows as a comment, with
/// the bits that differ. With `words`, every instruction's line ends with its words as a
/// comment. Returns how many were not decoded; an odd last word is left out.
pub fn disassemble(program: &[u32], words: bool, out: &mut dyn fmt::Write) -> Result<usize, fmt::Error> {
    let n = program.len() / 2;
    let at = |k: usize| decode([program[2 * k], program[2 * k + 1]]);
    // The branch targets inside the program (an address of n is its end).
    let target = |k: usize, i: &Inst| match i.op {
        Op::Br => Some((k as u32).wrapping_add(i.args[0].num)),
        Op::Ba => Some(i.args[0].num),
        _ => None,
    }
    .filter(|&t| t as usize <= n);
    let mut targets = [0u32; MAX_TARGETS];
    let mut count = 0;
    for k in 0..n {
        if let Some(t) = at(k).ok().and_then(|i| target(k, &i))
            && count < MAX_TARGETS
            && !targets[..count].contains(&t)
        {
            targets[count] = t;
            count += 1;
        }
    }
    let targets = &targets[..count];
    let mut unknown = 0;
    for k in 0..=n {
        if targets.contains(&(k as u32)) {
            writeln!(out, "l{k}:")?;
        }
        if k == n {
            break;
        }
        let w = [program[2 * k], program[2 * k + 1]];
        let mut line = Line::default();
        match at(k) {
            Ok(i) => {
                let label = target(k, &i).filter(|t| targets.contains(t));
                fmt::Write::write_fmt(&mut line, format_args!("{}", Labelled(&i, label)))?;
                if words {
                    line.pad(48);
                    fmt::Write::write_fmt(&mut line, format_args!(" ; {:08x} {:08x}", w[0], w[1]))?;
                }
            }
            Err(_) => {
                unknown += 1;
                fmt::Write::write_fmt(&mut line, format_args!(".words {:#010x}, {:#010x}", w[0], w[1]))?;
                if let Some((i, d)) = nearest(w)
                    && d[0].count_ones() + d[1].count_ones() <= NEAR_BITS
                {
                    line.pad(48);
                    fmt::Write::write_fmt(
                        &mut line,
                        format_args!(" ; near {} (but for {:08x} {:08x})", Labelled(&i, None), d[0], d[1]),
                    )?;
                }
            }
        }
        writeln!(out, "    {}", line.as_str())?;
    }
    Ok(unknown)
}

/// An instruction printed with its branch target as a label.
struct Labelled<'a>(&'a Inst, Option<u32>);

impl fmt::Display for Labelled<'_> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        fmt_inst(self.0, f, self.1)
    }
}

/// A line of the listing, on the stack (no allocator).
struct Line {
    buf: [u8; 320],
    len: usize,
}

impl Default for Line {
    fn default() -> Line {
        Line { buf: [0; 320], len: 0 }
    }
}

impl Line {
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    fn pad(&mut self, width: usize) {
        while self.len < width.min(self.buf.len()) {
            self.buf[self.len] = b' ';
            self.len += 1;
        }
    }
}

impl fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        if end > self.buf.len() {
            return Err(fmt::Error);
        }
        self.buf[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}
