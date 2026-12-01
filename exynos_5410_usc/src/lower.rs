//! From the values to instructions: each operation to the instructions that do it, their
//! operands fitted to what the encoding takes, then registers for the temporaries.
//!
//! **Fitting by encoding.** Which banks, swizzles and modifiers an operand slot takes is in
//! `exynos_5410_usse`'s encoder, which refuses what the hardware cannot do. So an operand's
//! forms are tried there in turn (a vector source's register pair and swizzle, a component, an
//! immediate), each with the other operands plain; a commutative operation also tries its
//! sources swapped; and a source no form of which fits is copied to a temporary first, where
//! it plainly does. No table of the encoding's rules is kept here.
//!
//! **Registers.** Before allocation a computed value has a virtual register of as many
//! components as it has floats (rounded up to a pair: the vector instructions read and write
//! register pairs, at even numbers). Each component lives from the instruction that writes it
//! to the last that reads it; an instruction reads its sources before it writes, so its
//! destination may take a register that a source's component ends in. Allocation is first fit,
//! the values in the order they start. An output written last by a single value's
//! instructions is written in place by them, when they take the output's bank and nothing in
//! between reads or writes those registers.

use exynos_5410_usse::{Bank, Inst, MAX_ARGS, Mods, Op, Operand, PackFormat, Swizzle, encode};

use crate::ir::{Builder, Loc, MAX_VALUES, Node, Ty, Value};
use crate::{Error, MAX_INSTS, Program};

/// The most virtual registers.
const MAX_VREGS: usize = 192;
/// The temporaries to allocate: r0..r119 (a pair field ends at r120).
const TEMPS: u32 = 120;
/// No virtual register.
const NO: u16 = u16::MAX;
/// The same component order.
const IDENTITY: [u8; 4] = [0, 1, 2, 3];

/// Where a source's components are.
#[derive(Clone, Copy, Debug)]
enum Base {
    /// In place, from this register.
    Fixed(Bank, u32),
    /// A virtual register.
    V(u16),
    /// An integer constant.
    Imm(u32),
}

/// A value as an operation reads it: where it is, which of its components (registers) in
/// which order, and its modifiers.
#[derive(Clone, Copy, Debug)]
struct Src {
    base: Base,
    swz: [u8; 4],
    n: u8,
    neg: bool,
    abs: bool,
}

impl Src {
    const fn at(base: Base, n: u8) -> Src {
        Src { base, swz: IDENTITY, n, neg: false, abs: false }
    }

    /// The component lane `lane` reads (a single float is read by every lane).
    fn comp(&self, lane: usize) -> u8 {
        if self.n == 1 { self.swz[0] } else { self.swz[lane] }
    }

    fn plain(&self) -> bool {
        !self.neg && !self.abs
    }
}

/// An operand's virtual register: from component `off`, the components `comps` (a bit each,
/// of the register's) read, or written if `def`.
#[derive(Clone, Copy, Debug)]
struct Ref {
    vreg: u16,
    off: u8,
    comps: u8,
    def: bool,
}

const NOREF: Ref = Ref { vreg: NO, off: 0, comps: 0, def: false };

/// An instruction, its virtual registers not yet numbered.
#[derive(Clone, Copy, Debug)]
struct MInst {
    inst: Inst,
    refs: [Ref; MAX_ARGS],
    /// The registers each in-place operand covers from its number.
    width: [u8; MAX_ARGS],
    dead: bool,
}

#[derive(Clone, Copy, Debug)]
struct VReg {
    /// Its components, and the registers it takes.
    n: u8,
    size: u8,
    /// 2 for floats (pairs), 1 for an integer.
    align: u8,
    /// Written in place (an output's registers).
    fixed: Option<(Bank, u32)>,
    phys: u32,
}

/// What an instruction's operand is to be.
#[derive(Clone, Copy, Debug)]
enum Spec {
    /// Written: a virtual register's components from `off` (`mask` the instruction's write
    /// mask, 0 for its default).
    Dest { vreg: u16, off: u8, mask: u8, comps: u8 },
    /// As it is, covering `width` registers.
    Fixed(Operand, u8),
    /// A vector source: per lane written, the component it reads.
    Vec(Src, [Option<u8>; 2]),
    /// A complex instruction's source, the component.
    Comp(Src, u8),
    /// A 32-bit register (the component), or an immediate.
    Word(Src, u8),
    /// Two components in a register pair, in order.
    Pair(Src, [u8; 2]),
}

impl Spec {
    fn src(&self) -> Option<Src> {
        match *self {
            Spec::Vec(s, _) | Spec::Comp(s, _) | Spec::Word(s, _) | Spec::Pair(s, _) => Some(s),
            _ => None,
        }
    }

    fn with_src(self, s: Src) -> Spec {
        match self {
            Spec::Vec(_, c) => Spec::Vec(s, c),
            Spec::Comp(_, c) => Spec::Comp(s, c),
            Spec::Word(_, c) => Spec::Word(s, c),
            Spec::Pair(_, c) => Spec::Pair(s, c),
            other => other,
        }
    }

    /// The operand used while another is tried: a temporary, read or written plainly.
    fn neutral(&self) -> Operand {
        match *self {
            Spec::Dest { mask, .. } => Operand::r(0).mask(mask),
            Spec::Fixed(o, _) => o,
            _ => Operand::r(0),
        }
    }
}

/// The swizzles tried for a pair read with lanes x, y given (`None`: not written, anything):
/// the plain ones first, so a listing reads as written by hand.
fn swizzles(l: [Option<u8>; 2], f: &mut dyn FnMut([u8; 4]) -> bool) -> bool {
    match l {
        [Some(a), Some(b)] => {
            (a == b && f([a; 4])) || f([a, b, a + 2, b + 2]) || (0..16).any(|k| f([a, b, k & 3, k >> 2]))
        }
        [Some(a), None] => f([a; 4]) || (0..64).any(|k| f([a, k & 3, k >> 2 & 3, k >> 4])),
        _ => false,
    }
}

struct Lower<'b> {
    b: &'b Builder,
    insts: [MInst; MAX_INSTS],
    n: usize,
    vregs: [VReg; MAX_VREGS],
    nv: usize,
    srcs: [Option<Src>; MAX_VALUES],
}

/// An operand as tried: the encoder's operand and its virtual register.
type Choice = (Operand, Ref, u8);

impl<'b> Lower<'b> {
    fn vreg(&mut self, ty: Ty) -> Result<u16, Error> {
        if self.nv == MAX_VREGS {
            return Err(Error::Full);
        }
        let (size, align) = match ty {
            Ty::Float(n) => (n.div_ceil(2) * 2, 2),
            Ty::Int => (1, 1),
        };
        self.vregs[self.nv] = VReg { n: ty.regs(), size, align, fixed: None, phys: 0 };
        self.nv += 1;
        Ok(self.nv as u16 - 1)
    }

    /// The operand as encoded: a virtual register at its place (`phys`) or at r0 (while
    /// fitting, where only the bank and the parity matter).
    fn place(&self, mut o: Operand, r: Ref, phys: bool) -> Operand {
        if r.vreg == NO {
            return o;
        }
        let v = &self.vregs[r.vreg as usize];
        match v.fixed {
            Some((bank, n)) => {
                o.bank = bank;
                o.num = n + r.off as u32;
            }
            None => {
                o.bank = Bank::Temp;
                o.num = if phys { v.phys } else { 0 } + r.off as u32;
            }
        }
        o
    }

    fn realize(&self, m: &MInst, phys: bool) -> Inst {
        let mut i = m.inst;
        for k in 0..MAX_ARGS {
            i.args[k] = self.place(i.args[k], m.refs[k], phys);
        }
        i
    }

    /// Each form `spec` can take, to `f` until it says yes.
    fn forms(&self, spec: &Spec, f: &mut dyn FnMut(Choice) -> bool) -> bool {
        // A source's register `c` components on, as an operand, and its width.
        let reg = |s: &Src, c: u8| -> Option<(Operand, Ref)> {
            match s.base {
                Base::Fixed(bank, r) => Some((Operand::new(bank, r + c as u32), NOREF)),
                Base::V(v) => Some((Operand::r(c as u32), Ref { vreg: v, off: c, comps: 0, def: false })),
                Base::Imm(_) => None,
            }
        };
        // Whether register `c` on is at an even number.
        let even = |s: &Src, c: u8| match s.base {
            Base::Fixed(_, r) => (r + c as u32).is_multiple_of(2),
            _ => c.is_multiple_of(2),
        };
        let mods = |mut o: Operand, s: &Src| {
            o.neg = s.neg;
            o.abs = s.abs;
            o
        };
        match *spec {
            Spec::Dest { vreg, off, mask, comps } => {
                f((Operand::r(off as u32).mask(mask), Ref { vreg, off, comps, def: true }, 2))
            }
            Spec::Fixed(o, w) => f((o, NOREF, w)),
            Spec::Vec(s, lanes) => {
                let present = lanes.iter().flatten();
                let lo = present.clone().min().copied().unwrap_or(0);
                let hi = present.max().copied().unwrap_or(0);
                // The pair from component o, each lane's component o or o + 1.
                for o in [lo, lo.wrapping_sub(1)] {
                    if o > lo || hi > o + 1 || !even(&s, o) {
                        continue;
                    }
                    let Some((op, mut r)) = reg(&s, o) else { return false };
                    let rel = lanes.map(|l| l.map(|c| c - o));
                    for c in lanes.iter().flatten() {
                        r.comps |= 1 << c;
                    }
                    if swizzles(rel, &mut |sw| f((mods(op, &s).swz(Swizzle::new(sw)), r, 2))) {
                        return true;
                    }
                }
                false
            }
            Spec::Comp(s, c) => {
                for o in [c, c.wrapping_sub(1)] {
                    if o > c || !even(&s, o) {
                        continue;
                    }
                    let Some((op, mut r)) = reg(&s, o) else { return false };
                    r.comps |= 1 << c;
                    if f((mods(op, &s).comp(c - o), r, 2)) {
                        return true;
                    }
                }
                false
            }
            Spec::Word(s, c) => {
                if !s.plain() {
                    return false;
                }
                if let Base::Imm(v) = s.base {
                    return f((Operand::imm(v), NOREF, 0));
                }
                let Some((op, mut r)) = reg(&s, c) else { return false };
                r.comps |= 1 << c;
                f((op, r, 1))
            }
            Spec::Pair(s, [a, b]) => {
                if !s.plain() || b != a + 1 || !even(&s, a) {
                    return false;
                }
                let Some((op, mut r)) = reg(&s, a) else { return false };
                r.comps |= 3 << a;
                f((op, r, 2))
            }
        }
    }

    fn inst(&self, op: Op, mods: Mods, ops: &[Operand]) -> Inst {
        Inst::new(op, ops).with(mods)
    }

    fn encodes(&self, op: Op, mods: Mods, ch: &[Choice]) -> bool {
        let mut ops = [Operand::r(0); MAX_ARGS];
        for (k, c) in ch.iter().enumerate() {
            ops[k] = self.place(c.0, c.1, false);
        }
        encode(&self.inst(op, mods, &ops[..ch.len()])).is_ok()
    }

    /// The first form of each operand that encodes with the others plain, if all have one
    /// and they encode together; else the operands with none.
    fn fit(&self, op: Op, mods: Mods, specs: &[Spec]) -> Result<[Choice; MAX_ARGS], u8> {
        let mut chosen = [(Operand::r(0), NOREF, 0); MAX_ARGS];
        let mut neutral = [(Operand::r(0), NOREF, 0u8); MAX_ARGS];
        for (k, s) in specs.iter().enumerate() {
            neutral[k].0 = s.neutral();
        }
        let mut failing = 0u8;
        for (k, s) in specs.iter().enumerate() {
            let mut trial = neutral;
            let found = self.forms(s, &mut |c| {
                trial[k] = c;
                if self.encodes(op, mods, &trial[..specs.len()]) {
                    chosen[k] = c;
                    true
                } else {
                    false
                }
            });
            if !found {
                failing |= 1 << k;
            }
        }
        if failing == 0 && self.encodes(op, mods, &chosen[..specs.len()]) {
            Ok(chosen)
        } else {
            Err(failing.max(1))
        }
    }

    fn push(&mut self, op: Op, mods: Mods, n: usize, ch: &[Choice; MAX_ARGS]) -> Result<(), Error> {
        if self.n == MAX_INSTS {
            return Err(Error::Full);
        }
        let mut ops = [Operand::r(0); MAX_ARGS];
        let mut refs = [NOREF; MAX_ARGS];
        let mut width = [0; MAX_ARGS];
        for k in 0..n {
            (ops[k], refs[k], width[k]) = ch[k];
        }
        self.insts[self.n] = MInst { inst: self.inst(op, mods, &ops[..n]), refs, width, dead: false };
        self.n += 1;
        Ok(())
    }

    /// An instruction `op` with operands `specs`; `swaps`, pairs of sources that may trade
    /// places. Sources no form of which fits are copied to temporaries.
    fn select(&mut self, op: Op, mods: Mods, specs: &[Spec], swaps: &[(usize, usize)]) -> Result<(), Error> {
        let mut s = [Spec::Fixed(Operand::r(0), 0); MAX_ARGS];
        s[..specs.len()].copy_from_slice(specs);
        let n = specs.len();
        let first = match self.fit(op, mods, &s[..n]) {
            Ok(ch) => return self.push(op, mods, n, &ch),
            Err(f) => f,
        };
        for &(a, b) in swaps {
            let mut t = s;
            t.swap(a, b);
            if let Ok(ch) = self.fit(op, mods, &t[..n]) {
                return self.push(op, mods, n, &ch);
            }
        }
        for k in 0..n {
            if first >> k & 1 != 0
                && let Some(src) = s[k].src()
            {
                let int = matches!(s[k], Spec::Word(..));
                s[k] = s[k].with_src(self.copy(src, int)?);
            }
        }
        match self.fit(op, mods, &s[..n]) {
            Ok(ch) => self.push(op, mods, n, &ch),
            Err(_) => Err(Error::Encode(op)),
        }
    }

    /// `s` copied into a new temporary, its components in order and its modifiers applied.
    fn copy(&mut self, s: Src, int: bool) -> Result<Src, Error> {
        let d = self.vreg(if int { Ty::Int } else { Ty::Float(s.n) })?;
        if let Base::Imm(v) = s.base {
            self.select(Op::Limm, Mods::SKIPINV, &[dest(d, 0), Spec::Fixed(Operand::imm(v), 0)], &[])?;
            return Ok(Src::at(Base::V(d), 1));
        }
        let plain = Src { neg: false, abs: false, ..s };
        let out = Src::at(Base::V(d), s.n);
        for i in 0..s.n {
            self.select(Op::Mov, Mods::SKIPINV, &[dest(d, i), Spec::Word(plain, s.swz[i as usize])], &[])?;
            // A float's sign is its top bit.
            let bits = |m: u32| Spec::Word(Src::at(Base::Imm(m), 1), 0);
            if s.abs {
                self.select(Op::And, Mods::SKIPINV, &[dest(d, i), Spec::Word(out, i), bits(0x7fff_ffff)], &[])?;
            }
            if s.neg {
                self.select(Op::Xor, Mods::SKIPINV, &[dest(d, i), Spec::Word(out, i), bits(0x8000_0000)], &[])?;
            }
        }
        Ok(out)
    }

    fn src(&self, v: Value) -> Src {
        self.srcs[v.0 as usize].expect("a value before its use")
    }

    /// The instructions of value `k`, or how it is read if it needs none.
    fn value(&mut self, k: usize) -> Result<(), Error> {
        let (node, ty) = self.b.nodes[k];
        let n = ty.regs();
        let src = match node {
            Node::Input(Loc { bank, reg }) => Src::at(Base::Fixed(bank, reg), n),
            Node::ConstI(v) => Src::at(Base::Imm(v), 1),
            Node::Swizzle(v, sel) => {
                let s = self.src(v);
                let mut swz = [0; 4];
                for i in 0..n as usize {
                    swz[i] = s.comp(sel[i] as usize);
                }
                Src { swz, n, ..s }
            }
            Node::Neg(v) => {
                let s = self.src(v);
                Src { neg: !s.neg, ..s }
            }
            Node::Abs(v) => Src { abs: true, neg: false, ..self.src(v) },
            _ => {
                let d = self.vreg(ty)?;
                self.compute(node, n, d)?;
                Src::at(Base::V(d), n)
            }
        };
        self.srcs[k] = Some(src);
        Ok(())
    }

    fn compute(&mut self, node: Node, n: u8, d: u16) -> Result<(), Error> {
        let s = Mods::SKIPINV;
        let pairs = |n: u8| (0..n.div_ceil(2)).map(move |h| (2 * h, if 2 * h + 1 < n { Some(2 * h + 1) } else { None }));
        let vec = |src: Src, (l0, l1): (u8, Option<u8>)| {
            Spec::Vec(src, [Some(src.comp(l0 as usize)), l1.map(|l| src.comp(l as usize))])
        };
        let half = |(l0, l1): (u8, Option<u8>)| {
            let two = l1.is_some();
            Spec::Dest { vreg: d, off: l0, mask: if two { 3 } else { 1 }, comps: if two { 3 << l0 } else { 1 << l0 } }
        };
        match node {
            Node::ConstF(c) => {
                for i in 0..n {
                    self.select(Op::Limm, s, &[dest(d, i), Spec::Fixed(Operand::imm(c[i as usize].to_bits()), 0)], &[])?;
                }
            }
            Node::Float(op, a, b) => {
                let (a, b) = (self.src(a), self.src(b));
                for h in pairs(n) {
                    self.select(op, s, &[half(h), vec(a, h), vec(b, h)], &[(1, 2)])?;
                }
            }
            Node::Mad(a, b, c) => {
                let (a, b, c) = (self.src(a), self.src(b), self.src(c));
                for h in pairs(n) {
                    self.select(Op::Vmad, s, &[half(h), vec(a, h), vec(b, h), vec(c, h)], &[(1, 2)])?;
                }
            }
            Node::Frac(a) => {
                let a = self.src(a);
                for h in pairs(n) {
                    self.select(Op::Vfrc, s, &[half(h), vec(a, h), vec(a, h)], &[])?;
                }
            }
            Node::Complex(op, a) => {
                let a = self.src(a);
                for i in 0..n {
                    let dst = Spec::Dest { vreg: d, off: i & !1, mask: 1 << (i & 1), comps: 1 << i };
                    self.select(op, s, &[dst, Spec::Comp(a, a.comp(i as usize))], &[])?;
                }
            }
            Node::Vec(parts, count) => {
                let mut k = 0;
                for &p in &parts[..count as usize] {
                    let mut ps = self.src(p);
                    if !ps.plain() {
                        ps = self.copy(ps, false)?;
                    }
                    for j in 0..ps.n {
                        self.select(Op::Mov, s, &[dest(d, k), Spec::Word(ps, ps.swz[j as usize])], &[])?;
                        k += 1;
                    }
                }
            }
            Node::Unpack(a) => {
                let a = self.src(a);
                let w = Spec::Word(a, a.swz[0]);
                let op = Op::Vpck(PackFormat::F32, PackFormat::U8);
                for (off, sw) in [(0, Swizzle::XYZW), (2, Swizzle::new([2, 3, 2, 3]))] {
                    let dst = Spec::Dest { vreg: d, off, mask: 3, comps: 3 << off };
                    self.select(op, s.with(Mods::SCALE), &[dst, w, swizzle(sw)], &[])?;
                }
            }
            Node::Pack(a) => {
                let a = self.src(a);
                let lo = Spec::Pair(a, [a.comp(0), a.comp(1)]);
                let hi = Spec::Pair(a, [a.comp(2), a.comp(3)]);
                let op = Op::Vpck(PackFormat::U8, PackFormat::F32);
                self.select(op, s.with(Mods::SCALE), &[dest(d, 0), lo, hi, swizzle(Swizzle::XYZW)], &[])?;
            }
            Node::Sample2d(coord, state) => {
                let c = self.src(coord);
                let drc = Spec::Fixed(Operand::new(Bank::Drc, 0), 0);
                let coord = Spec::Pair(c, [c.comp(0), c.comp(1)]);
                self.select(Op::Smp2d, s, &[dest(d, 0), coord, Spec::Fixed(Operand::sa(state), 4), drc], &[])?;
                self.select(Op::Wdf, Mods(0), &[drc], &[])?;
            }
            Node::Int(op, a, b) => {
                let (a, b) = (self.src(a), self.src(b));
                let commutes = matches!(op, Op::And | Op::Or | Op::Xor | Op::Iaddu16 | Op::Imulu16);
                let swaps: &[(usize, usize)] = if commutes { &[(1, 2)] } else { &[] };
                self.select(op, s, &[dest(d, 0), Spec::Word(a, a.swz[0]), Spec::Word(b, b.swz[0])], swaps)?;
            }
            Node::Input(_) | Node::ConstI(_) | Node::Swizzle(..) | Node::Neg(_) | Node::Abs(_) => unreachable!(),
        }
        Ok(())
    }

    /// The output `v` to `loc`; the virtual register and the copies, if they may go.
    fn output(&mut self, loc: Loc, v: Value) -> Result<Option<(u16, usize, usize)>, Error> {
        let mut s = self.src(v);
        let n = self.b.ty(v).map_or(1, Ty::regs);
        let at = |i: u8| Spec::Fixed(Operand::new(loc.bank, loc.reg + i as u32), 1);
        if let Base::Imm(x) = s.base {
            self.select(Op::Limm, Mods::SKIPINV, &[at(0), Spec::Fixed(Operand::imm(x), 0)], &[])?;
            return Ok(None);
        }
        if !s.plain() {
            s = self.copy(s, false)?;
        }
        let start = self.n;
        for i in 0..n {
            self.select(Op::Mov, Mods::SKIPINV, &[at(i), Spec::Word(s, s.comp(i as usize))], &[])?;
        }
        Ok(match s.base {
            Base::V(r) if s.swz[..n as usize] == IDENTITY[..n as usize] && self.vregs[r as usize].n == n => {
                Some((r, start, self.n))
            }
            _ => None,
        })
    }

    /// Whether the virtual register `v` may be written in place at `loc` instead of being
    /// copied there by the instructions `copies`.
    fn coalesce(&mut self, v: u16, loc: Loc, copies: (usize, usize)) -> bool {
        if self.vregs[v as usize].fixed.is_some() {
            return false;
        }
        let n = copies.1 - copies.0;
        self.vregs[v as usize].fixed = Some((loc.bank, loc.reg));
        for m in &mut self.insts[copies.0..copies.1] {
            m.dead = true;
        }
        let mut first = None;
        let mut ok = true;
        for (j, m) in self.insts[..self.n].iter().enumerate() {
            if m.dead {
                continue;
            }
            let mine = m.refs.iter().any(|r| r.vreg == v);
            if mine && encode(&self.realize(m, false)).is_err() {
                ok = false;
                break;
            }
            if first.is_none() && m.refs.iter().any(|r| r.vreg == v && r.def) {
                first = Some(j);
                continue;
            }
            // After the first write, nothing else may use those registers.
            if first.is_some() {
                let i = self.realize(m, false);
                for (k, o) in i.operands().iter().enumerate() {
                    if m.refs[k].vreg == v || o.bank != loc.bank {
                        continue;
                    }
                    let w = m.width[k].max(1) as u32;
                    if o.num < loc.reg + n as u32 && loc.reg < o.num + w {
                        ok = false;
                    }
                }
            }
        }
        if !ok {
            self.vregs[v as usize].fixed = None;
            for m in &mut self.insts[copies.0..copies.1] {
                m.dead = false;
            }
        }
        ok
    }

    /// Registers for the temporaries; how many there are.
    fn allocate(&mut self) -> Result<u32, Error> {
        // Each component's first write and last read: an instruction j reads at 2j, writes at
        // 2j + 1.
        let mut live = [[(u32::MAX, 0u32); 4]; MAX_VREGS];
        for (j, m) in self.insts[..self.n].iter().enumerate() {
            if m.dead {
                continue;
            }
            for r in m.refs.iter().filter(|r| r.vreg != NO) {
                let at = 2 * j as u32 + r.def as u32;
                for c in 0..4 {
                    if r.comps >> c & 1 != 0 {
                        let l = &mut live[r.vreg as usize][c];
                        l.0 = l.0.min(at);
                        l.1 = l.1.max(at);
                    }
                }
            }
        }
        let start = |v: usize| live[v].iter().map(|l| l.0).min().unwrap_or(u32::MAX);
        let mut order = [0u16; MAX_VREGS];
        for (k, o) in order[..self.nv].iter_mut().enumerate() {
            *o = k as u16;
        }
        order[..self.nv].sort_unstable_by_key(|&v| start(v as usize));
        let mut done = [false; MAX_VREGS];
        let mut temps = 0;
        for &v in &order[..self.nv] {
            let v = v as usize;
            if self.vregs[v].fixed.is_some() || start(v) == u32::MAX {
                continue;
            }
            let (size, align) = (self.vregs[v].size as u32, self.vregs[v].align as u32);
            let free = |base: u32| {
                (0..size as usize).all(|c| {
                    let a = live[v][c];
                    a.0 == u32::MAX
                        || (0..self.nv).filter(|&u| done[u]).all(|u| {
                            let p = self.vregs[u].phys;
                            (0..self.vregs[u].size as usize).all(|m| {
                                let b = live[u][m];
                                p + m as u32 != base + c as u32 || b.0 == u32::MAX || a.1 < b.0 || b.1 < a.0
                            })
                        })
                })
            };
            let base = (0..TEMPS - size + 1).step_by(align as usize).find(|&b| free(b)).ok_or(Error::Registers)?;
            self.vregs[v].phys = base;
            done[v] = true;
            let used = (0..size).filter(|&c| live[v][c as usize].0 != u32::MAX).max().unwrap_or(0);
            temps = temps.max(base + used + 1);
        }
        Ok(temps)
    }
}

fn dest(vreg: u16, i: u8) -> Spec {
    Spec::Dest { vreg, off: i, mask: 0, comps: 1 << i }
}

fn swizzle(s: Swizzle) -> Spec {
    Spec::Fixed(Operand::new(Bank::Swizzle, s.0 as u32), 0)
}

/// [`Builder::compile`].
pub(crate) fn compile(b: &Builder) -> Result<Program, Error> {
    if let Some(e) = b.error {
        return Err(e);
    }
    let blank = Inst::new(Op::Mov, &[]);
    let mut l = Lower {
        b,
        insts: [MInst { inst: blank, refs: [NOREF; MAX_ARGS], width: [0; MAX_ARGS], dead: false }; MAX_INSTS],
        n: 0,
        vregs: [VReg { n: 0, size: 0, align: 1, fixed: None, phys: 0 }; MAX_VREGS],
        nv: 0,
        srcs: [None; MAX_VALUES],
    };
    // The values the outputs need.
    let mut needed = [false; MAX_VALUES];
    for &(_, v) in &b.outputs[..b.outs] {
        needed[v.0 as usize] = true;
    }
    for k in (0..b.len).rev() {
        if !needed[k] {
            continue;
        }
        let mut need = |v: Value| needed[v.0 as usize] = true;
        match b.nodes[k].0 {
            Node::Input(_) | Node::ConstF(_) | Node::ConstI(_) => {}
            Node::Swizzle(a, _) | Node::Neg(a) | Node::Abs(a) | Node::Frac(a) | Node::Complex(_, a) => need(a),
            Node::Unpack(a) | Node::Pack(a) | Node::Sample2d(a, _) => need(a),
            Node::Float(_, a, c) | Node::Int(_, a, c) => {
                need(a);
                need(c);
            }
            Node::Mad(a, c, d) => {
                need(a);
                need(c);
                need(d);
            }
            Node::Vec(p, n) => p[..n as usize].iter().for_each(|&v| need(v)),
        }
    }
    for k in 0..b.len {
        if needed[k] {
            l.value(k)?;
        }
    }
    let mut copies = [None; crate::ir::MAX_OUTPUTS];
    for (k, &(loc, v)) in b.outputs[..b.outs].iter().enumerate() {
        copies[k] = l.output(loc, v)?;
    }
    for (k, c) in copies[..b.outs].iter().enumerate() {
        if let Some((v, s, e)) = *c {
            l.coalesce(v, b.outputs[k].0, (s, e));
        }
    }
    let temps = l.allocate()?;
    let mut p = Program::empty(temps);
    for m in l.insts[..l.n].iter().filter(|m| !m.dead) {
        let i = l.realize(m, true);
        let w = encode(&i).map_err(|_| Error::Encode(i.op))?;
        p.push(i, w);
    }
    Ok(p)
}
