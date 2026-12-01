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
//!
//! **Dot products** of three or four floats are two dual-issue pairs: `vmov4 i0, a` (its
//! other operation a `frcp` into the result's register, written again next), then `vdp4 d,
//! i0, b` (its other a `frcp` into i1). Their sources are read four registers from an even
//! number; a negated first source's sign goes on the second.
//!
//! **Constants in loops.** A constant a loop's body loads (`limm`) is loaded before the
//! outermost loop instead, once: the program is lowered once to find them, then again with
//! them loaded there (unless that runs out of temporaries).
//!
//! **Single floats** are made in a pair's first register, at an even number. Where every
//! instruction that reads or writes one encodes with it at an odd number (a pair's second
//! register: a vector instruction writes lane y and reads its sources' lane y there, a source
//! is read through the pair below with `.y`), the allocator may put it there, so that two
//! share a pair. A program is compiled both ways; the fewer instructions, then temporaries.
//!
//! **Loops.** A loop is a body and a branch back to its start while its test holds (after a
//! test that skips it, for a `while` loop). Each value carried round it has a register: its
//! initial value copied there before the loop, the next turn's at the end (or computed there in
//! place, when nothing reads the register between). A register written before a loop and read
//! in it lives to the loop's branch back, as the next turn reads it again; what a loop reads is
//! live at its end.

use exynos_5410_usse::{
    Bank, Chan, Cond, Inst, MAX_ARGS, Mods, Op, Operand, PackFormat, Pred, Second, Swizzle, Test, encode,
};

use crate::ir::{Builder, Loc, MAX_CARRIED, MAX_VALUES, Node, Ty, Value};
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
#[derive(Clone, Copy, Debug, PartialEq)]
enum Base {
    /// In place, from this register.
    Fixed(Bank, u32),
    /// A virtual register.
    V(u16),
    /// An integer constant.
    Imm(u32),
    /// Float constants, a component each (modifiers applied to the bits): read from the
    /// hardware's constants where one matches ([`HW_CONSTANTS`]), else loaded.
    Float([u32; 4]),
}

/// The hardware's constants as the vector instructions read them: `cN` is pair N, lanes x and
/// y (measured: `vadd r0, r2, c8` gives 512.0, 1024.0; c9 2048.0, 4096.0; z and w read 0).
/// `mov cN` reads pair N's first. The values are `libusc`'s (`g_asVecHardwareConstants`,
/// 64 pairs; 50..55 reserved, `None`).
#[rustfmt::skip]
const HW_CONSTANTS: [Option<[u32; 2]>; 64] = {
    const V: [[u32; 2]; 64] = [
        [0x0000_0000, 0x0000_0000], [0x0000_0000, 0x3f80_0000], [0x3f80_0000, 0x0000_0000], [0x3f80_0000, 0x3f80_0000],
        [0x4000_0000, 0x4080_0000], [0x4100_0000, 0x4180_0000], [0x4200_0000, 0x4280_0000], [0x4300_0000, 0x4380_0000],
        [0x4400_0000, 0x4480_0000], [0x4500_0000, 0x4580_0000], [0x4600_0000, 0x4680_0000], [0x4700_0000, 0x4780_0000],
        [0x3f00_0000, 0x3e80_0000], [0x3e00_0000, 0x3d80_0000], [0x3d00_0000, 0x3c80_0000], [0x3c00_0000, 0x3b80_0000],
        [0x3b00_0000, 0x3a80_0000], [0x3a00_0000, 0x3980_0000], [0x3900_0000, 0x3880_0000], [0x3800_0000, 0x3780_0000],
        [0x402d_f854, 0x3ebc_5ab2], [0x3fb5_04f3, 0x3f35_04f3], [0x4049_0fdb, 0x3fc9_0fdb], [0x3f49_0fdb, 0x3ec9_0fdb],
        [0x40c9_0fdb, 0x4149_0fdb], [0x41c9_0fdb, 0x0000_0000], [0x3780_0000, 0x3800_0000], [0x3780_0080, 0x3800_0100],
        [0x35d0_0d01, 0x37b6_0b61], [0x3988_8889, 0x3b2a_aaab], [0x3caa_aaab, 0x3e00_0000], [0x3f00_0000, 0x3f80_0000],
        [0x0000_0000, 0x3c00_0000], [0x0000_0000, 0x0000_0000], [0x3c00_3c00, 0x3c00_3c00], [0x4400_4000, 0x4c00_4800],
        [0x5400_5000, 0x5c00_5800], [0x6400_6000, 0x6c00_6800], [0x7400_7000, 0x0000_7800], [0x3400_3800, 0x2c00_3000],
        [0x2400_2800, 0x1c00_2000], [0x1400_1800, 0x0c00_1000], [0x0400_0800, 0x0000_0000], [0x35e2_416f, 0x0000_0000],
        [0x39a8_3da8, 0x0000_0000], [0x3e48_4248, 0x3648_3a48], [0x4a48_4648, 0x0000_4e48], [0x0000_0000, 0x0000_0000],
        [0x0000_0000, 0x1955_0c44], [0x3000_2555, 0x3c00_3800], [0, 0], [0, 0],
        [0, 0], [0, 0], [0, 0], [0, 0],
        [0xffff_ffff, 0x0000_0000], [0xffff_ffff, 0x0000_0000], [0xffff_ffff, 0x0000_0000], [0xffff_ffff, 0x0000_0000],
        [0x7fff_7fff, 0x0000_0000], [0x7fff_7fff, 0x0000_0000], [0x7fff_7fff, 0x0000_0000], [0x7fff_7fff, 0x0000_0000],
    ];
    let mut t = [None; 64];
    let mut k = 0;
    while k < 64 {
        if k < 50 || k > 55 {
            t[k] = Some(V[k]);
        }
        k += 1;
    }
    t
};

/// `x` if it is a float the folding takes: finite, and not subnormal (which the GPU may flush).
fn plain(x: f32) -> Option<f32> {
    (x == 0.0 || x.is_normal()).then_some(x)
}

/// `x` + `y` as `vadd` computes it: to the nearest, ties to even (measured: 1 + 2^-24 gives 1.0),
/// as the host's.
fn add(x: f32, y: f32) -> Option<f32> {
    plain(plain(x)? + plain(y)?)
}

/// `x` × `y` as `vmul` (and `vmad`'s product) computes it: to the nearest, but ties up
/// (measured: (1 + 2^-12)^2 gives 1 + 2^-11 + 2^-23, not to even), so a tie is not folded
/// (which way a negative one goes is not measured). The exact product, in `f64`.
fn mul(x: f32, y: f32) -> Option<f32> {
    let p = plain(x)? as f64 * plain(y)? as f64;
    let r = p as f32;
    if r as f64 != p {
        // Not exact: the two floats around it, and whether it is half way.
        let (lo, hi) = if (r as f64) < p { (r, r.next_up()) } else { (r.next_down(), r) };
        if p - lo as f64 == hi as f64 - p {
            return None;
        }
    }
    plain(r)
}

/// Whether operand `k` of `op` reads a vector four registers wide (z and w from the next
/// pair): the two-source instructions' first (measured: `vadd r4, r0.zwzw, r6` reads r2, r3).
/// `vmad`'s sources read 0 for z and w (measured, in each slot), as a constant does.
fn wide(op: Op, k: usize) -> bool {
    k == 1 && matches!(op, Op::Vadd | Op::Vmul | Op::Vmin | Op::Vmax | Op::Vfrc | Op::Vdsx | Op::Vdsy | Op::Vdp)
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
    /// A predicated instruction's destination: where it does not run, the value there stays,
    /// so it is read too.
    keeps: Ref,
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

/// Constants loaded in loops: the outermost loop's `Loop` node, the lanes and how many (0:
/// an integer, the first lane).
#[derive(Clone, Copy, Debug)]
struct Hoists {
    items: [(u16, [u32; 4], u8); 16],
    len: usize,
}

const NO_HOISTS: Hoists = Hoists { items: [(0, [0; 4], 0); 16], len: 0 };

impl Hoists {
    fn push(&mut self, item: (u16, [u32; 4], u8)) {
        if self.len < self.items.len() {
            self.items[self.len] = item;
            self.len += 1;
        }
    }
}

/// A value carried round a loop, as lowered.
#[derive(Clone, Copy, Debug)]
struct Carried {
    /// Its register, and the next turn's value's (`NO` if it is not one whole).
    reg: u16,
    next: u16,
    /// The loop's first instruction, its end's test, its branch back; the copies into the
    /// register.
    start: usize,
    test: usize,
    back: usize,
    copies: (usize, usize),
}

/// What an instruction's operand is to be.
#[derive(Clone, Copy, Debug)]
enum Spec {
    /// Written: a virtual register's components from `off` (`mask` the instruction's write
    /// mask, 0 for its default).
    Dest { vreg: u16, off: u8, mask: u8, comps: u8 },
    /// As it is, covering `width` registers.
    Fixed(Operand, u8),
    /// A vector source: the lanes written (of the source, as [`Src::comp`] reads them; a
    /// copy of the source to a temporary keeps them).
    Vec(Src, [Option<u8>; 2]),
    /// A complex instruction's source, the lane.
    Comp(Src, u8),
    /// A 32-bit register (the lane), or an immediate.
    Word(Src, u8),
    /// Two lanes in a register pair, in order.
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
    /// The integer constants copied to temporaries, and where.
    imms: [(u32, u16); 16],
    nimm: usize,
    /// The float constants loaded into temporaries (lanes, how many), and where.
    floats: [([u32; 4], u8, u16); 16],
    nfloat: usize,
    /// The parts of `vec`s that are computed values: the `vec`, the part's first component in
    /// it, the part, and its copies (instructions).
    parts: [(u16, u8, u16, usize, usize); 32],
    nparts: usize,
    /// The predicate and the test of the instruction [`Lower::select`] makes (not of its
    /// copies).
    ctl: (Pred, Option<Test>),
    /// The blocks being lowered, the innermost last: each one's result, its branch
    /// (instruction) to patch, the constants copied before it (which alone stay copied after
    /// it).
    blocks: [(u16, usize, usize, usize); 8],
    nblock: usize,
    /// The blocks' and loops' branches and the instructions they go to.
    branches: [(usize, usize); 32],
    nbranch: usize,
    /// The loops being lowered, the innermost last: each one's first instruction, its test's
    /// branch past it (a `while` loop's), the constants copied before it.
    loops: [(usize, Option<usize>, usize, usize); 8],
    nloop: usize,
    /// The loops lowered: each one's first instruction and its branch back.
    spans: [(usize, usize); 16],
    nspan: usize,
    /// The values carried round them.
    carried: [Carried; 32],
    ncarried: usize,
    /// The values the outputs need.
    needed: [bool; MAX_VALUES],
    /// The products computed by the sum that reads them ([`compile`]).
    fused: [bool; MAX_VALUES],
    /// The integer virtual registers.
    int: [bool; MAX_VREGS],
    /// The outermost loop being lowered (its `Loop` node).
    outermost: u16,
    /// The constants to load before each outermost loop, and those found loaded in loops.
    hoist: Hoists,
    found: Hoists,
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
        self.int[self.nv] = ty == Ty::Int;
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
        self.realize_with(m, phys, NO)
    }

    /// Whether `v` is a single float in a temporary.
    fn single(&self, v: u16) -> bool {
        let r = &self.vregs[v as usize];
        r.n == 1 && r.fixed.is_none() && (r.align == 2 || r.size == 1) && !self.int[v as usize]
    }

    /// The instruction as encoded, `odd` (a virtual register, or `NO`) placed one register on
    /// (to try it at an odd number). A single float at an odd register is read and written
    /// through the pair below it: a vector instruction writing it writes lane y, its sources'
    /// lane y reading what their lane x did; a vector source reads `.y` for `.x`, a complex
    /// instruction's source the component after.
    fn realize_with(&self, m: &MInst, phys: bool, odd: u16) -> Inst {
        let mut i = m.inst;
        let n = i.operands().len();
        let at = |o: Operand, r: Ref| {
            let mut o = self.place(o, r, phys);
            if odd != NO && r.vreg == odd {
                o.num += 1;
            }
            o
        };
        // A dual-issue pair's second operation: its operands' references after the first's.
        if let Some(mut sec) = i.second {
            let ns = sec.operands().len();
            for (j, o) in sec.args.iter_mut().enumerate().take(ns) {
                *o = at(*o, m.refs.get(n + j).copied().unwrap_or(NOREF));
            }
            for k in 0..n {
                i.args[k] = at(i.args[k], m.refs[k]);
            }
            i.second = Some(sec);
            return i;
        }
        for k in 0..MAX_ARGS {
            i.args[k] = at(i.args[k], m.refs[k]);
        }
        let vector = matches!(i.op, Op::Vadd | Op::Vmul | Op::Vmin | Op::Vmax | Op::Vmad | Op::Vfrc);
        let complex = matches!(i.op, Op::Vrcp | Op::Vrsq | Op::Vlog | Op::Vexp);
        if !vector && !complex {
            return i;
        }
        let moved: [bool; MAX_ARGS] = core::array::from_fn(|k| {
            let r = m.refs[k];
            k < n && r.vreg != NO && i.args[k].bank == Bank::Temp && i.args[k].num % 2 == 1 && self.single(r.vreg)
        });
        let lanes = |o: &Operand| core::array::from_fn::<u8, 4, _>(|l| (o.swizzle.0 >> (3 * l) & 7) as u8);
        if moved[0] && m.refs[0].def && i.args[0].mask == 1 {
            i.args[0].num -= 1;
            i.args[0].mask = 2;
            if vector {
                for o in &mut i.args[1..n] {
                    let mut l = lanes(o);
                    l[1] = l[0];
                    o.swizzle = Swizzle::new(l);
                }
            }
        }
        for (k, o) in i.args.iter_mut().enumerate().take(n).skip(1) {
            if !moved[k] || m.refs[k].def {
                continue;
            }
            o.num -= 1;
            if vector {
                o.swizzle = Swizzle::new(lanes(o).map(|c| if c == 0 { 1 } else { c }));
            } else {
                o.comp += 1;
            }
        }
        i
    }

    /// Each form `spec` can take, to `f` until it says yes.
    fn forms(&self, spec: &Spec, wide: bool, f: &mut dyn FnMut(Choice) -> bool) -> bool {
        // A source's register `c` components on, as an operand, and its width.
        let reg = |s: &Src, c: u8| -> Option<(Operand, Ref)> {
            match s.base {
                Base::Fixed(bank, r) => Some((Operand::new(bank, r + c as u32), NOREF)),
                Base::V(v) => Some((Operand::r(c as u32), Ref { vreg: v, off: c, comps: 0, def: false })),
                Base::Imm(_) | Base::Float(_) => None,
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
                let lanes = lanes.map(|l| l.map(|l| s.comp(l as usize)));
                let present = lanes.iter().flatten();
                let lo = present.clone().min().copied().unwrap_or(0);
                let hi = present.max().copied().unwrap_or(0);
                // From component o, each lane's component o to o + 1 (a pair); or, from a
                // temporary or a primary, o to o + 3 (a vector source reads four registers
                // from its number: measured, `vadd r4, r0.zwzw, r6` reads r2, r3). A
                // constant's z, w read 0 (measured): pairs only.
                if let Base::Float(v) = s.base {
                    // A hardware constant's pair holding the lanes' values, or their negations
                    // (read negated, where the slot takes it).
                    for neg in [false, true] {
                        let sign = if neg { 0x8000_0000 } else { 0 };
                        let want = lanes.map(|l| l.map(|c| v[c as usize] ^ sign));
                        for (n, pair) in HW_CONSTANTS.iter().enumerate() {
                            let Some(pair) = pair else { continue };
                            let sel = want.map(|w| w.and_then(|w| pair.iter().position(|&p| p == w).map(|i| i as u8)));
                            if want.iter().zip(&sel).any(|(w, s)| w.is_some() && s.is_none()) {
                                continue;
                            }
                            let mut op = Operand::new(Bank::Const, n as u32);
                            op.neg = neg;
                            if swizzles(sel, &mut |sw| f((op.swz(Swizzle::new(sw)), NOREF, 0))) {
                                return true;
                            }
                        }
                    }
                    return false;
                }
                let wide = match s.base {
                    Base::V(_) | Base::Fixed(Bank::Temp | Bank::Primary, _) if wide => 3,
                    _ => 1,
                };
                for d in 0..=wide {
                    let Some(o) = lo.checked_sub(d) else { break };
                    if hi > o + wide || !even(&s, o) {
                        continue;
                    }
                    let Some((op, mut r)) = reg(&s, o) else {
                        return false;
                    };
                    let rel = lanes.map(|l| l.map(|c| c - o));
                    for c in lanes.iter().flatten() {
                        r.comps |= 1 << c;
                    }
                    let width = if hi - o > 1 { 4 } else { 2 };
                    if swizzles(rel, &mut |sw| f((mods(op, &s).swz(Swizzle::new(sw)), r, width))) {
                        return true;
                    }
                }
                false
            }
            Spec::Comp(s, c) => {
                let c = s.comp(c as usize);
                for o in [c, c.wrapping_sub(1)] {
                    if o > c || !even(&s, o) {
                        continue;
                    }
                    let Some((op, mut r)) = reg(&s, o) else {
                        return false;
                    };
                    r.comps |= 1 << c;
                    if f((mods(op, &s).comp(c - o), r, 2)) {
                        return true;
                    }
                }
                false
            }
            Spec::Word(s, c) => {
                let c = s.comp(c as usize);
                if !s.plain() {
                    return false;
                }
                if let Base::Imm(v) = s.base {
                    return f((Operand::imm(v), NOREF, 0));
                }
                if let Base::Float(v) = s.base {
                    // `cN` as a 32-bit source: pair N's first (measured with `mov`).
                    let n = HW_CONSTANTS.iter().position(|p| p.is_some_and(|p| p[0] == v[c as usize]));
                    return n.is_some_and(|n| f((Operand::new(Bank::Const, n as u32), NOREF, 0)));
                }
                let Some((op, mut r)) = reg(&s, c) else {
                    return false;
                };
                r.comps |= 1 << c;
                f((op, r, 1))
            }
            Spec::Pair(s, [a, b]) => {
                let (a, b) = (s.comp(a as usize), s.comp(b as usize));
                if !s.plain() || b != a + 1 || !even(&s, a) {
                    return false;
                }
                let Some((op, mut r)) = reg(&s, a) else {
                    return false;
                };
                r.comps |= 3 << a;
                f((op, r, 2))
            }
        }
    }

    fn inst(&self, op: Op, mods: Mods, ops: &[Operand]) -> Inst {
        let mut i = match self.ctl.1 {
            Some(t) => Inst::new_test(op, t, ops),
            None => Inst::new(op, ops),
        };
        i.pred = self.ctl.0;
        i.with(mods)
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
            let found = self.forms(s, wide(op, k), &mut |c| {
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
        if failing == 0 && self.encodes(op, mods, &chosen[..specs.len()]) { Ok(chosen) } else { Err(failing.max(1)) }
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
        let keeps = if self.ctl.0 != Pred::None && refs[0].def { Ref { def: false, ..refs[0] } } else { NOREF };
        self.insts[self.n] = MInst { inst: self.inst(op, mods, &ops[..n]), refs, width, dead: false, keeps };
        self.n += 1;
        Ok(())
    }

    /// An instruction `op` with operands `specs`; `swaps`, pairs of sources that may trade
    /// places. Sources no form of which fits are copied to temporaries.
    fn select(&mut self, op: Op, mods: Mods, specs: &[Spec], swaps: &[(usize, usize)]) -> Result<(), Error> {
        let mut s = [Spec::Fixed(Operand::r(0), 0); MAX_ARGS];
        s[..specs.len()].copy_from_slice(specs);
        let n = specs.len();
        let mut first = match self.fit(op, mods, &s[..n]) {
            Ok(ch) => return self.push(op, mods, n, &ch),
            Err(f) => f,
        };
        // Of the orders the swaps allow, the one with the fewest sources to copy.
        let original = s;
        for &(a, b) in swaps {
            let mut t = original;
            t.swap(a, b);
            match self.fit(op, mods, &t[..n]) {
                Ok(ch) => return self.push(op, mods, n, &ch),
                Err(f) if f.count_ones() < first.count_ones() => {
                    first = f;
                    s = t;
                }
                Err(_) => {}
            }
        }
        // The copies run always, and test nothing.
        let ctl = core::mem::replace(&mut self.ctl, (Pred::None, None));
        for k in 0..n {
            if first >> k & 1 != 0
                && let Some(src) = s[k].src()
            {
                let int = matches!(s[k], Spec::Word(..));
                s[k] = s[k].with_src(self.copy(src, int)?);
            }
        }
        self.ctl = ctl;
        match self.fit(op, mods, &s[..n]) {
            Ok(ch) => self.push(op, mods, n, &ch),
            Err(_) => Err(Error::Encode(op)),
        }
    }

    /// `s` copied into a new temporary, its components in order and its modifiers applied.
    fn copy(&mut self, s: Src, int: bool) -> Result<Src, Error> {
        if let Base::Float(c) = s.base {
            return self.load(c, s);
        }
        let d = self.vreg(if int { Ty::Int } else { Ty::Float(s.n) })?;
        if let Base::Imm(v) = s.base {
            // One copy of each constant.
            if let Some(&(_, r)) = self.imms[..self.nimm].iter().find(|c| c.0 == v) {
                self.nv -= 1;
                return Ok(Src::at(Base::V(r), 1));
            }
            self.select(Op::Limm, Mods::SKIPINV, &[dest(d, 0), Spec::Fixed(Operand::imm(v), 0)], &[])?;
            if self.nloop > 0 {
                self.found.push((self.outermost, [v, 0, 0, 0], 0));
            }
            if self.nimm < self.imms.len() {
                self.imms[self.nimm] = (v, d);
                self.nimm += 1;
            }
            return Ok(Src::at(Base::V(d), 1));
        }
        let plain = Src { neg: false, abs: false, ..s };
        let out = Src::at(Base::V(d), s.n);
        // A float's sign is its top bit: |x| is an `and`, −x an `xor`, each straight from the
        // source; a plain copy a `mov`.
        let bits = |m: u32| Spec::Word(Src::at(Base::Imm(m), 1), 0);
        for i in 0..s.n {
            let mut from = Spec::Word(plain, i);
            if s.abs {
                self.select(Op::And, Mods::SKIPINV, &[dest(d, i), from, bits(0x7fff_ffff)], &[])?;
                from = Spec::Word(out, i);
            }
            if s.neg {
                self.select(Op::Xor, Mods::SKIPINV, &[dest(d, i), from, bits(0x8000_0000)], &[])?;
            }
            if !s.abs && !s.neg {
                self.select(Op::Mov, Mods::SKIPINV, &[dest(d, i), from], &[])?;
            }
        }
        Ok(out)
    }

    /// The float constants `c` as `s` reads them, loaded into a temporary by `limm`; the same
    /// lanes loaded once.
    fn load(&mut self, c: [u32; 4], s: Src) -> Result<Src, Error> {
        let mut lanes = [0; 4];
        for (i, l) in lanes.iter_mut().enumerate().take(s.n as usize) {
            *l = c[s.swz[i] as usize];
        }
        if let Some(&(_, _, r)) = self.floats[..self.nfloat].iter().find(|f| f.0 == lanes && f.1 == s.n) {
            return Ok(Src::at(Base::V(r), s.n));
        }
        let d = self.vreg(Ty::Float(s.n))?;
        for i in 0..s.n {
            self.select(Op::Limm, Mods::SKIPINV, &[dest(d, i), Spec::Fixed(Operand::imm(lanes[i as usize]), 0)], &[])?;
        }
        if self.nloop > 0 {
            self.found.push((self.outermost, lanes, s.n));
        }
        if self.nfloat < self.floats.len() {
            self.floats[self.nfloat] = (lanes, s.n, d);
            self.nfloat += 1;
        }
        Ok(Src::at(Base::V(d), s.n))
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
            Node::ConstF(c) => Src::at(Base::Float(c), n),
            Node::Swizzle(v, sel) => {
                let s = self.src(v);
                let mut swz = [0; 4];
                for i in 0..n as usize {
                    swz[i] = s.comp(sel[i] as usize);
                }
                Src { swz, n, ..s }
            }
            // On a constant, applied to its bits.
            Node::Neg(v) => match self.src(v) {
                s @ Src { base: Base::Float(c), .. } => Src { base: Base::Float(c.map(|x| x ^ 0x8000_0000)), ..s },
                s => Src { neg: !s.neg, ..s },
            },
            Node::Abs(v) => match self.src(v) {
                s @ Src { base: Base::Float(c), .. } => Src { base: Base::Float(c.map(|x| x & 0x7fff_ffff)), ..s },
                s => Src { abs: true, neg: false, ..s },
            },
            Node::If(cond, a, b) => {
                self.begin_if(k, cond, a, b)?;
                Src::at(Base::Imm(0), 1)
            }
            Node::Else(_) => {
                self.begin_else(k)?;
                Src::at(Base::Imm(0), 1)
            }
            Node::EndIf(o, t, e) => {
                let has_else = matches!(self.b.nodes[o.0 as usize].0, Node::Else(_));
                Src::at(Base::V(self.end_if(if has_else { e } else { t }, n)?), n)
            }
            Node::Loop(cond, a, b, tested) => {
                self.begin_loop(k, tested.then_some((cond, a, b)))?;
                Src::at(Base::Imm(0), 1)
            }
            // Placed by the loop's start.
            Node::Phi(..) => self.srcs[k].ok_or(Error::Block)?,
            Node::Carry(..) => Src::at(Base::Imm(0), 1),
            Node::EndLoop(l, cond, a, b) => {
                self.end_loop(l.0 as usize, cond, a, b)?;
                Src::at(Base::Imm(0), 1)
            }
            Node::After(p) => self.src(p),
            Node::Select(cond, a, b, t, e) if self.fold_test(cond, a, b).is_some() => {
                self.src(if self.fold_test(cond, a, b) == Some(true) { t } else { e })
            }
            _ if self.fused[k] => match self.fold(node, n) {
                Some(c) => {
                    self.fused[k] = false;
                    Src::at(Base::Float(c), n)
                }
                None => Src::at(Base::V(NO), n),
            },
            _ => match self.fold(node, n) {
                Some(c) => Src::at(Base::Float(c), n),
                None => {
                    let d = self.vreg(ty)?;
                    self.compute(node, n, d)?;
                    Src::at(Base::V(d), n)
                }
            },
        };
        self.srcs[k] = Some(src);
        Ok(())
    }

    /// Whether a − b meets `cond`, if both are constants: a − b in `f32`, as `vadd` computes it.
    fn fold_test(&self, cond: Cond, a: Value, b: Value) -> Option<bool> {
        let at = |v: Value| match self.src(v) {
            s @ Src { base: Base::Float(c), .. } => Some(f32::from_bits(c[s.comp(0) as usize])),
            _ => None,
        };
        let d = at(a)? - at(b)?;
        Some(match cond {
            Cond::Gt => d > 0.0,
            Cond::Ge => d >= 0.0,
            Cond::Eq => d == 0.0,
            Cond::Lt => d < 0.0,
            Cond::Le => d <= 0.0,
            Cond::Ne => d != 0.0,
        })
    }

    /// `node`'s value if it is an operation on float constants that the host computes as the
    /// GPU does ([`add`], [`mul`]; `mad` the product, then the sum), or constants put
    /// together.
    fn fold(&self, node: Node, n: u8) -> Option<[u32; 4]> {
        let consts = |v: Value| match self.src(v) {
            Src { base: Base::Float(c), .. } => Some(self.src(v)).map(|s| (c, s)),
            _ => None,
        };
        let mut out = [0u32; 4];
        match node {
            Node::Float(op, a, b) => {
                let ((ca, sa), (cb, sb)) = (consts(a)?, consts(b)?);
                for (i, o) in out.iter_mut().enumerate().take(n as usize) {
                    let x = f32::from_bits(ca[sa.comp(i) as usize]);
                    let y = f32::from_bits(cb[sb.comp(i) as usize]);
                    *o = match op {
                        Op::Vadd => add(x, y)?,
                        Op::Vmul => mul(x, y)?,
                        Op::Vmin => plain(x.min(plain(y)?))?,
                        Op::Vmax => plain(x.max(plain(y)?))?,
                        _ => return None,
                    }
                    .to_bits();
                }
            }
            Node::Mad(a, b, c) => {
                let ((ca, sa), (cb, sb), (cc, sc)) = (consts(a)?, consts(b)?, consts(c)?);
                for (i, o) in out.iter_mut().enumerate().take(n as usize) {
                    let x = f32::from_bits(ca[sa.comp(i) as usize]);
                    let y = f32::from_bits(cb[sb.comp(i) as usize]);
                    let z = f32::from_bits(cc[sc.comp(i) as usize]);
                    *o = add(mul(x, y)?, z)?.to_bits();
                }
            }
            Node::Vec(parts, count) => {
                let mut k = 0;
                for &p in &parts[..count as usize] {
                    let (c, sp) = consts(p)?;
                    for j in 0..sp.n as usize {
                        out[k] = c[sp.comp(j) as usize];
                        k += 1;
                    }
                }
            }
            _ => return None,
        }
        Some(out)
    }

    /// The factors of `v` if it is a product computed by its sum (or the negation of one), and
    /// whether negated.
    fn product(&self, v: Value) -> Option<(Value, Value, bool)> {
        let (m, neg) = match self.b.nodes[v.0 as usize].0 {
            Node::Neg(m) => (m, true),
            _ => (v, false),
        };
        match self.b.nodes[m.0 as usize].0 {
            Node::Float(Op::Vmul, x, y) if self.fused[m.0 as usize] => Some((x, y, neg)),
            _ => None,
        }
    }

    /// `s` negated: a constant's bits, else the modifier.
    fn negated(&self, s: Src) -> Src {
        match s.base {
            Base::Float(c) => Src { base: Base::Float(c.map(|x| x ^ 0x8000_0000)), ..s },
            _ => Src { neg: !s.neg, ..s },
        }
    }

    /// p0 = `a` − `b` meets `cond` (channel x).
    fn test(&mut self, cond: Cond, a: Src, b: Src) -> Result<(), Error> {
        let one = |x: Src| Spec::Vec(x, [Some(0), None]);
        let nb = minus(b);
        self.ctl = (Pred::None, Some(Test { cond, chan: Chan::C0 }));
        let test = [Spec::Fixed(Operand::discard(), 0), Spec::Fixed(Operand::p(0), 0), one(a), one(nb)];
        let r = self.select(Op::Vadd, Mods::SKIPINV, &test, &[]);
        self.ctl = (Pred::None, None);
        r
    }

    /// `src` plain (copied if not), `int` the type's.
    fn plain(&mut self, src: Src, int: bool) -> Result<Src, Error> {
        if src.plain() { Ok(src) } else { self.copy(src, int) }
    }

    /// The `EndIf` of the block `If` `k` starts, and its `Else` if it has one.
    fn block_of(&self, k: usize) -> Result<(usize, Option<usize>), Error> {
        let els = (k + 1..self.b.len).find(|&e| matches!(self.b.nodes[e].0, Node::Else(s) if s.0 as usize == k));
        let opener = els.unwrap_or(k);
        let end = (opener + 1..self.b.len)
            .find(|&e| matches!(self.b.nodes[e].0, Node::EndIf(s, ..) if s.0 as usize == opener))
            .ok_or(Error::Block)?;
        Ok((end, els))
    }

    /// A branch where `pred` holds (`Pred::None`: always), its target set when it is emitted.
    fn branch(&mut self, pred: Pred) -> Result<usize, Error> {
        if self.nbranch == self.branches.len() {
            return Err(Error::Full);
        }
        self.ctl = (pred, None);
        let r = self.select(Op::Br, Mods(0), &[Spec::Fixed(Operand::imm(0), 0)], &[]);
        self.ctl = (Pred::None, None);
        r?;
        Ok(self.n - 1)
    }

    /// The branch `br` goes to the next instruction.
    fn land(&mut self, br: usize) {
        self.branches[self.nbranch] = (br, self.n);
        self.nbranch += 1;
    }

    /// A block's start: the test, the result's `else` value (when there is no else block),
    /// and a branch over the block where the test fails.
    fn begin_if(&mut self, k: usize, cond: Cond, a: Value, b: Value) -> Result<(), Error> {
        let (e, els) = self.block_of(k)?;
        let (Node::EndIf(_, _, otherwise), ty) = self.b.nodes[e] else { unreachable!() };
        let (a, b) = (self.src(a), self.src(b));
        let d = self.vreg(ty)?;
        self.test(cond, a, b)?;
        if els.is_none() {
            let other = self.src(otherwise);
            let other = self.plain(other, ty == Ty::Int)?;
            for j in 0..ty.regs() {
                self.put(Mods::SKIPINV, d, j, other, j)?;
            }
        }
        if self.nblock == self.blocks.len() {
            return Err(Error::Full);
        }
        let br = self.branch(Pred::NotP0)?;
        self.blocks[self.nblock] = (d, br, self.nimm, self.nfloat);
        self.nblock += 1;
        Ok(())
    }

    /// The then block's end, the else block's start: the then value into the result, a branch
    /// over the else block, and the test's branch to it.
    fn begin_else(&mut self, k: usize) -> Result<(), Error> {
        let Node::Else(start) = self.b.nodes[k].0 else { unreachable!() };
        let (e, _) = self.block_of(start.0 as usize)?;
        let (Node::EndIf(_, then, _), ty) = self.b.nodes[e] else { unreachable!() };
        let (d, br, nimm, nfloat) = *self.blocks[..self.nblock].last().ok_or(Error::Block)?;
        let t = self.src(then);
        let t = self.plain(t, ty == Ty::Int)?;
        for j in 0..ty.regs() {
            self.put(Mods::SKIPINV, d, j, t, j)?;
        }
        let over = self.branch(Pred::None)?;
        self.land(br);
        self.blocks[self.nblock - 1].1 = over;
        (self.nimm, self.nfloat) = (nimm, nfloat);
        Ok(())
    }

    /// A block's end: its last value (the then block's, or the else block's) into the result,
    /// and the branch over it to the next instruction.
    fn end_if(&mut self, last: Value, n: u8) -> Result<u16, Error> {
        if self.nblock == 0 {
            return Err(Error::Block);
        }
        self.nblock -= 1;
        let (d, br, nimm, nfloat) = self.blocks[self.nblock];
        let int = self.b.ty(last) == Some(Ty::Int);
        let t = self.src(last);
        let t = self.plain(t, int)?;
        for j in 0..n {
            self.put(Mods::SKIPINV, d, j, t, j)?;
        }
        self.land(br);
        // What the block copied is not there where it did not run.
        (self.nimm, self.nfloat) = (nimm, nfloat);
        Ok(d)
    }

    /// The needed `Phi`s of the `Loop` `l`, each with its next turn's value (itself where it is
    /// not changed), and how many.
    fn phis(&self, l: usize) -> ([(usize, Value); MAX_CARRIED], usize) {
        let mut out = [(0, Value(0)); MAX_CARRIED];
        let mut n = 0;
        let phis =
            (l + 1..self.b.len).take_while(|&k| matches!(self.b.nodes[k].0, Node::Phi(m, _) if m.0 as usize == l));
        for p in phis.filter(|&k| self.needed[k]) {
            let next = (p + 1..self.b.len).find_map(|c| match self.b.nodes[c].0 {
                Node::Carry(q, v) if q.0 as usize == p => Some(v),
                _ => None,
            });
            out[n] = (p, next.unwrap_or(Value(p as u16)));
            n += 1;
        }
        (out, n)
    }

    /// A loop's start: a `while` loop's test, the carried values' initial values into their
    /// registers, the branch past the loop where the test fails.
    fn begin_loop(&mut self, k: usize, test: Option<(Cond, Value, Value)>) -> Result<(), Error> {
        if self.nloop == self.loops.len() {
            return Err(Error::Full);
        }
        let (phis, n) = self.phis(k);
        // The constants its body (and the loops in it) loads, loaded here.
        if self.nloop == 0 {
            self.outermost = k as u16;
            let hoist = self.hoist;
            for &(_, lanes, n) in hoist.items[..hoist.len].iter().filter(|h| h.0 as usize == k) {
                if n == 0 {
                    self.copy(Src::at(Base::Imm(lanes[0]), 1), true)?;
                } else {
                    self.load(lanes, Src::at(Base::Float(lanes), n))?;
                }
            }
        }
        // A constant the end's test compares with, loaded here once rather than on each turn
        // (where the test reads it from the hardware's, dropped as dead code).
        let end = (k + 1..self.b.len).find_map(|e| match self.b.nodes[e].0 {
            Node::EndLoop(m, _, _, b) if m.0 as usize == k => match self.b.nodes[b.0 as usize] {
                (Node::ConstF(c), ty) => Some(Src::at(Base::Float(c), ty.regs())),
                _ => self.srcs[b.0 as usize],
            },
            _ => None,
        });
        if let Some(s @ Src { base: Base::Float(_), .. }) = end.map(minus) {
            let Base::Float(c) = s.base else { unreachable!() };
            self.load(c, s)?;
        }
        if let Some((cond, a, b)) = test {
            let (a, b) = (self.src(a), self.src(b));
            self.test(cond, a, b)?;
        }
        for &(p, next) in &phis[..n] {
            let (Node::Phi(_, init), ty) = self.b.nodes[p] else { unreachable!() };
            let s = self.src(init);
            if next.0 as usize == p {
                // Never changed: the initial value, where it is.
                self.srcs[p] = Some(s);
                continue;
            }
            let d = self.vreg(ty)?;
            let s = self.plain(s, ty == Ty::Int)?;
            for j in 0..ty.regs() {
                self.put(Mods::SKIPINV, d, j, s, j)?;
            }
            self.srcs[p] = Some(Src::at(Base::V(d), ty.regs()));
        }
        let skip = if test.is_some() { Some(self.branch(Pred::NotP0)?) } else { None };
        self.loops[self.nloop] = (self.n, skip, self.nimm, self.nfloat);
        self.nloop += 1;
        Ok(())
    }

    /// A loop's end: the test, the next turn's values into the carried registers, the branch
    /// back where the test holds.
    fn end_loop(&mut self, l: usize, cond: Cond, a: Value, b: Value) -> Result<(), Error> {
        if self.nloop == 0 {
            return Err(Error::Block);
        }
        self.nloop -= 1;
        let (start, skip, nimm, nfloat) = self.loops[self.nloop];
        let (phis, n) = self.phis(l);
        let test = self.n;
        let (a, b) = (self.src(a), self.src(b));
        self.test(cond, a, b)?;
        let mut regs = [NO; MAX_CARRIED];
        for (j, &(p, next)) in phis[..n].iter().enumerate() {
            if let Some(Src { base: Base::V(d), .. }) = self.srcs[p]
                && next.0 as usize != p
            {
                regs[j] = d;
            }
        }
        // The next turn's values, plain (a register's own value out of order copied first).
        let mut nexts = [Src::at(Base::Imm(0), 1); MAX_CARRIED];
        let mut pending = [false; MAX_CARRIED];
        for (j, &(p, next)) in phis[..n].iter().enumerate() {
            if regs[j] == NO {
                continue;
            }
            let mut s = self.src(next);
            let ordered = s.swz[..s.n as usize] == IDENTITY[..s.n as usize];
            let own = matches!(s.base, Base::V(v) if v == regs[j]);
            if !s.plain() || (own && !ordered) {
                s = self.copy(s, self.b.nodes[p].1 == Ty::Int)?;
            }
            nexts[j] = s;
            pending[j] = !matches!(s.base, Base::V(v) if v == regs[j]);
        }
        // Into the registers, each read by the copies before it is written: a copy whose
        // register no other copy still to come reads, first; in a cycle, one register's value
        // copied aside and read from there.
        let reads = |s: &Src, r: u16| matches!(s.base, Base::V(v) if v == r);
        let mut records = [None; MAX_CARRIED];
        for j in (0..n).filter(|&j| regs[j] != NO && !pending[j]) {
            records[j] = Some(Carried { reg: regs[j], next: regs[j], start, test, back: 0, copies: (self.n, self.n) });
        }
        while let Some(first) = (0..n).find(|&j| pending[j]) {
            let free =
                (0..n).find(|&j| pending[j] && !(0..n).any(|i| i != j && pending[i] && reads(&nexts[i], regs[j])));
            let Some(j) = free else {
                let r = regs[first];
                let ty = self.b.nodes[phis[first].0].1;
                let aside = self.copy(Src::at(Base::V(r), ty.regs()), ty == Ty::Int)?;
                for s in nexts[..n].iter_mut().filter(|s| reads(s, r)) {
                    s.base = aside.base;
                }
                continue;
            };
            pending[j] = false;
            let (p, s, d) = (phis[j].0, nexts[j], regs[j]);
            let lo = self.n;
            for c in 0..self.b.nodes[p].1.regs() {
                self.put(Mods::SKIPINV, d, c, s, c)?;
            }
            let next = match s.base {
                Base::V(v) if s.swz[..s.n as usize] == IDENTITY[..s.n as usize] && self.vregs[v as usize].n == s.n => v,
                _ => NO,
            };
            records[j] = Some(Carried { reg: d, next, start, test, back: 0, copies: (lo, self.n) });
        }
        if self.nbranch + 2 > self.branches.len() || self.nspan == self.spans.len() {
            return Err(Error::Full);
        }
        let back = self.branch(Pred::P0)?;
        self.branches[self.nbranch] = (back, start);
        self.nbranch += 1;
        if let Some(s) = skip {
            self.land(s);
        }
        self.spans[self.nspan] = (start, back);
        self.nspan += 1;
        for c in records.into_iter().flatten() {
            if self.ncarried < self.carried.len() {
                self.carried[self.ncarried] = Carried { back, ..c };
                self.ncarried += 1;
            }
        }
        // What the loop copied is not there where it ran no turn.
        (self.nimm, self.nfloat) = (nimm, nfloat);
        Ok(())
    }

    /// The next turn's value of `c` computed in its register in the first place, when nothing
    /// reads a component of the register after that value has written it, up to the copies
    /// (which then copy the register onto itself), and the value is only in the loop.
    fn carry_in_place(&mut self, c: Carried) {
        let (d, v) = (c.reg, c.next);
        if v == NO || v == d {
            return;
        }
        let (rd, rv) = (self.vregs[d as usize], self.vregs[v as usize]);
        if rd.fixed.is_some() || rv.fixed.is_some() || (rd.n, rd.size, rd.align) != (rv.n, rv.size, rv.align) {
            return;
        }
        let uses = |m: &MInst, x: u16| m.refs.iter().chain([&m.keeps]).any(|r| r.vreg == x);
        let Some(f) = (0..self.n).find(|&j| self.insts[j].refs.iter().any(|r| r.vreg == v && r.def)) else {
            return;
        };
        let inner = self.spans[..self.nspan].iter().any(|&(s, b)| s > c.start && s <= f && f <= b);
        if f < c.start || f >= c.test || inner {
            return;
        }
        if (0..self.n).any(|j| (j < c.start || j > c.back) && uses(&self.insts[j], v)) {
            return;
        }
        let mut written = 0;
        for m in &self.insts[f..c.copies.0] {
            let all = m.refs.iter().chain([&m.keeps]);
            if all.clone().any(|r| r.vreg == d && r.comps & written != 0) {
                return;
            }
            written |= all.filter(|r| r.vreg == v && r.def).fold(0, |w, r| w | r.comps);
        }
        for m in &mut self.insts[..self.n] {
            for r in m.refs.iter_mut().chain([&mut m.keeps]) {
                if r.vreg == v {
                    r.vreg = d;
                }
            }
        }
        // Not to be written in place elsewhere.
        for p in &mut self.parts[..self.nparts] {
            if [p.0, p.2].iter().any(|&x| x == v || x == d) {
                p.0 = NO;
            }
        }
    }

    /// Component `j` of `src` (plain) into component `k` of `d`: a `mov`, or a constant the
    /// hardware does not have by `limm`.
    /// `s`'s `lanes` components read in place as a dual-issue pair's vector source (four
    /// registers from its number, `-` allowed if `neg`), if they are a register's, in order.
    fn in_place(&self, s: Src, lanes: u8, neg: bool) -> Option<(Operand, Ref)> {
        let l = lanes as usize;
        if s.abs || (s.neg && !neg) || s.n != lanes || s.swz[..l] != IDENTITY[..l] {
            return None;
        }
        let mut o = match s.base {
            Base::V(v) if v != NO => {
                return Some((
                    Operand { neg: s.neg, ..Operand::r(0) },
                    Ref { vreg: v, off: 0, comps: (1 << lanes) - 1, def: false },
                ));
            }
            Base::Fixed(bank, n) => Operand::new(bank, n),
            _ => return None,
        };
        o.neg = s.neg;
        Some((o, NOREF))
    }

    /// An instruction as it is, its operands' references (a dual-issue pair's second
    /// operation's after the first's).
    fn push_inst(&mut self, inst: Inst, refs: [Ref; MAX_ARGS], width: [u8; MAX_ARGS]) -> Result<(), Error> {
        if self.n == MAX_INSTS {
            return Err(Error::Full);
        }
        let keeps = if self.ctl.0 != Pred::None && refs[0].def { Ref { def: false, ..refs[0] } } else { NOREF };
        let mut inst = inst;
        inst.pred = self.ctl.0;
        self.insts[self.n] = MInst { inst, refs, width, dead: false, keeps };
        self.n += 1;
        Ok(())
    }

    /// `d` = a · b of `lanes` (3 or 4) floats, by two dual-issue pairs: a into the internal
    /// register i0 (`vmov4`; its second operation, a `frcp` of i1, writes `d`, which the next
    /// instruction writes again), then `vdp4 d, i0, b` (its second a `frcp` into i1, which
    /// nothing reads). Each pair reads four registers from a source's number (three lanes:
    /// the fourth unread); a source not read so in place is copied to a temporary first.
    fn dot(&mut self, lanes: u8, a: Src, b: Src, d: u16) -> Result<(), Error> {
        let (mov, dp) = if lanes == 4 { (Op::Vmov4, Op::Vdp4) } else { (Op::Vmov3, Op::Vdp3) };
        let s = Mods::SKIPINV;
        let i = |n: u32| Operand::new(Bank::Internal, n);
        let frcp =
            |d: Operand, x: Operand| Some(Second { op: Op::Frcp, args: [d, x, Operand::imm(0), Operand::imm(0)] });
        let out = Ref { vreg: d, off: 0, comps: 1, def: true };
        let pair = |l: &Self, a: (Operand, Ref), b: (Operand, Ref)| {
            let mut first = Inst::new(mov, &[i(0), a.0]).with(s);
            first.second = frcp(Operand::r(0), i(1));
            let mut then = Inst::new(dp, &[Operand::r(0), i(0), b.0]).with(s);
            then.second = frcp(i(1), i(2));
            let m1 = MInst {
                inst: first,
                refs: [NOREF, a.1, out, NOREF, NOREF],
                width: [0, 4, 1, 0, 0],
                dead: false,
                keeps: NOREF,
            };
            let m2 = MInst {
                inst: then,
                refs: [out, NOREF, b.1, NOREF, NOREF],
                width: [1, 0, 4, 0, 0],
                dead: false,
                keeps: NOREF,
            };
            let ok = encode(&l.realize(&m1, false)).is_ok() && encode(&l.realize(&m2, false)).is_ok();
            ok.then_some((m1, m2))
        };
        // The products the same either way: the one not read in place second (where it may
        // be negated), and a's sign on b.
        let (a, mut b) = if self.in_place(a, lanes, false).is_none() && self.in_place(b, lanes, false).is_some() {
            (b, a)
        } else {
            (a, b)
        };
        let a = if a.neg && !a.abs && !b.abs {
            b.neg = !b.neg;
            Src { neg: false, ..a }
        } else {
            a
        };
        // Sources not read in place copied (one copy if they are the same); then, if the pair
        // does not encode (a register out of its reach), those from other banks too.
        let same = |x: Src, y: Src| x.base == y.base && x.swz == y.swz && x.n == y.n && x.abs == y.abs;
        let mut srcs = [a, b];
        for round in 0..2 {
            let shared = same(srcs[0], srcs[1]) && !srcs[0].neg;
            for k in 0..2 {
                let x = srcs[k];
                let fixed = !matches!(x.base, Base::V(_));
                if self.in_place(x, lanes, k == 1).is_none() || (round == 1 && fixed) {
                    srcs[k] = if k == 1 && shared { Src { neg: x.neg, ..srcs[0] } } else { self.copy(x, false)? };
                }
            }
            let a = self.in_place(srcs[0], lanes, false).ok_or(Error::Encode(dp))?;
            let b = self.in_place(srcs[1], lanes, true).ok_or(Error::Encode(dp))?;
            if let Some((m1, m2)) = pair(self, a, b) {
                self.push_inst(m1.inst, m1.refs, m1.width)?;
                return self.push_inst(m2.inst, m2.refs, m2.width);
            }
        }
        Err(Error::Encode(dp))
    }

    fn put(&mut self, s: Mods, d: u16, k: u8, src: Src, j: u8) -> Result<(), Error> {
        match src.base {
            Base::Float(c)
                if !HW_CONSTANTS.iter().any(|p| p.is_some_and(|p| p[0] == c[src.comp(j as usize) as usize])) =>
            {
                let bits = Spec::Fixed(Operand::imm(c[src.comp(j as usize) as usize]), 0);
                self.select(Op::Limm, s, &[dest(d, k), bits], &[])
            }
            Base::Imm(v) => self.select(Op::Limm, s, &[dest(d, k), Spec::Fixed(Operand::imm(v), 0)], &[]),
            _ => self.select(Op::Mov, s, &[dest(d, k), Spec::Word(src, j)], &[]),
        }
    }

    fn compute(&mut self, node: Node, n: u8, d: u16) -> Result<(), Error> {
        let s = Mods::SKIPINV;
        let pairs =
            |n: u8| (0..n.div_ceil(2)).map(move |h| (2 * h, if 2 * h + 1 < n { Some(2 * h + 1) } else { None }));
        let vec = |src: Src, (l0, l1): (u8, Option<u8>)| Spec::Vec(src, [Some(l0), l1]);
        let half = |(l0, l1): (u8, Option<u8>)| {
            let two = l1.is_some();
            Spec::Dest { vreg: d, off: l0, mask: if two { 3 } else { 1 }, comps: if two { 3 << l0 } else { 1 << l0 } }
        };
        match node {
            Node::Float(Op::Vadd, a, b) if self.product(a).is_some() || self.product(b).is_some() => {
                let (p, c) = if self.product(a).is_some() { (a, b) } else { (b, a) };
                let (x, y, neg) = self.product(p).unwrap();
                let (x, y, c) = (self.src(x), self.src(y), self.src(c));
                let x = if neg { self.negated(x) } else { x };
                for h in pairs(n) {
                    self.select(Op::Vmad, s, &[half(h), vec(x, h), vec(y, h), vec(c, h)], &[(1, 2)])?;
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
            Node::Dot(a, b) => {
                let lanes = match self.b.ty(a) {
                    Some(Ty::Float(k)) => k,
                    _ => 4,
                };
                let (a, b) = (self.src(a), self.src(b));
                self.dot(lanes, a, b, d)?;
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
                    self.select(op, s, &[dst, Spec::Comp(a, i)], &[])?;
                }
            }
            Node::Vec(parts, count) => {
                let mut k = 0;
                for &p in &parts[..count as usize] {
                    let mut ps = self.src(p);
                    if !ps.plain() {
                        ps = self.copy(ps, false)?;
                    }
                    // A computed part, whole and in order: it may be written in place later
                    // (`compile`, after the outputs).
                    if let Base::V(v) = ps.base
                        && ps.swz[..ps.n as usize] == IDENTITY[..ps.n as usize]
                        && self.vregs[v as usize].n == ps.n
                        && self.nparts < self.parts.len()
                    {
                        self.parts[self.nparts] = (d, k, v, self.n, self.n + ps.n as usize);
                        self.nparts += 1;
                    }
                    for j in 0..ps.n {
                        self.put(s, d, k, ps, j)?;
                        k += 1;
                    }
                }
            }
            Node::Select(cond, a, b, t, e) => {
                let int = self.b.ty(t) == Some(Ty::Int);
                let (a, b) = (self.src(a), self.src(b));
                let (mut t, mut e) = (self.src(t), self.src(e));
                for x in [&mut t, &mut e] {
                    if !x.plain() {
                        *x = self.copy(*x, int)?;
                    }
                }
                // p0 = a − b meets the condition, then else, and where p0 holds, then.
                self.test(cond, a, b)?;
                for j in 0..n {
                    self.put(s, d, j, e, j)?;
                }
                self.ctl = (Pred::P0, None);
                let r = (0..n).try_for_each(|j| self.put(s, d, j, t, j));
                self.ctl = (Pred::None, None);
                r?;
            }
            Node::Unpack(a) => {
                let a = self.src(a);
                let w = Spec::Word(a, 0);
                let op = Op::Vpck(PackFormat::F32, PackFormat::U8);
                for (off, sw) in [(0, Swizzle::XYZW), (2, Swizzle::new([2, 3, 2, 3]))] {
                    let dst = Spec::Dest { vreg: d, off, mask: 3, comps: 3 << off };
                    self.select(op, s.with(Mods::SCALE), &[dst, w, swizzle(sw)], &[])?;
                }
            }
            Node::Pack(a) => {
                let a = self.src(a);
                let lo = Spec::Pair(a, [0, 1]);
                let hi = Spec::Pair(a, [2, 3]);
                let op = Op::Vpck(PackFormat::U8, PackFormat::F32);
                self.select(op, s.with(Mods::SCALE), &[dest(d, 0), lo, hi, swizzle(Swizzle::XYZW)], &[])?;
            }
            Node::Sample2d(coord, state) => {
                let c = self.src(coord);
                let drc = Spec::Fixed(Operand::new(Bank::Drc, 0), 0);
                let coord = Spec::Pair(c, [0, 1]);
                self.select(Op::Smp2d, s, &[dest(d, 0), coord, Spec::Fixed(Operand::sa(state), 4), drc], &[])?;
                self.select(Op::Wdf, Mods(0), &[drc], &[])?;
            }
            Node::Int(op, a, b) => {
                let (a, b) = (self.src(a), self.src(b));
                let commutes = matches!(op, Op::And | Op::Or | Op::Xor | Op::Iaddu16 | Op::Imulu16);
                let swaps: &[(usize, usize)] = if commutes { &[(1, 2)] } else { &[] };
                self.select(op, s, &[dest(d, 0), Spec::Word(a, 0), Spec::Word(b, 0)], swaps)?;
            }
            Node::Input(_)
            | Node::ConstI(_)
            | Node::ConstF(_)
            | Node::Swizzle(..)
            | Node::Neg(_)
            | Node::Abs(_)
            | Node::If(..)
            | Node::Else(_)
            | Node::EndIf(..)
            | Node::Loop(..)
            | Node::Phi(..)
            | Node::Carry(..)
            | Node::EndLoop(..)
            | Node::After(_) => {
                unreachable!()
            }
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
        if let Base::Float(c) = s.base {
            for i in 0..n {
                let bits = Spec::Fixed(Operand::imm(c[s.comp(i as usize) as usize]), 0);
                self.select(Op::Limm, Mods::SKIPINV, &[at(i), bits], &[])?;
            }
            return Ok(None);
        }
        if !s.plain() {
            s = self.copy(s, false)?;
        }
        let start = self.n;
        for i in 0..n {
            self.select(Op::Mov, Mods::SKIPINV, &[at(i), Spec::Word(s, i)], &[])?;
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
        let first =
            (0..self.n).find(|&j| !self.insts[j].dead && self.insts[j].refs.iter().any(|r| r.vreg == v && r.def));
        // From the first write on, nothing else may use those registers; in a loop, from its
        // start (the next turn runs it again after the write).
        let from =
            first.map(|f| self.spans[..self.nspan].iter().filter(|s| s.0 <= f && f <= s.1).fold(f, |a, s| a.min(s.0)));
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
            if Some(j) != first && from.is_some_and(|f| j >= f) {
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

    /// Drops the instructions whose results nothing reads (a constant loaded whole and then
    /// read from the hardware's in part): from the last back, an instruction that writes only
    /// temporaries no later instruction reads.
    fn dead_code(&mut self) {
        let mut read = [0u8; MAX_VREGS];
        for j in (0..self.n).rev() {
            // At a loop's branch back, what its body reads is read after: on the next turn.
            for &(s, _) in self.spans[..self.nspan].iter().filter(|s| s.1 == j) {
                for m in self.insts[s..=j].iter().filter(|m| !m.dead) {
                    for r in m.refs.iter().chain([&m.keeps]).filter(|r| r.vreg != NO && !r.def) {
                        read[r.vreg as usize] |= r.comps;
                    }
                }
            }
            let m = &self.insts[j];
            if m.dead {
                continue;
            }
            let d = m.refs[0];
            let writes_temps = d.def && d.vreg != NO && self.vregs[d.vreg as usize].fixed.is_none();
            if writes_temps && read[d.vreg as usize] & d.comps == 0 {
                self.insts[j].dead = true;
                continue;
            }
            for r in m.refs.iter().chain([&m.keeps]).filter(|r| r.vreg != NO && !r.def) {
                read[r.vreg as usize] |= r.comps;
            }
        }
    }

    /// The single floats that may go at odd registers: each instruction reading or writing
    /// one encodes with it there.
    fn odd_singles(&mut self) {
        for v in 0..self.nv as u16 {
            if !self.single(v) {
                continue;
            }
            let ok = self.insts[..self.n]
                .iter()
                .filter(|m| !m.dead && m.refs.iter().chain([&m.keeps]).any(|r| r.vreg == v))
                .all(|m| encode(&self.realize_with(m, false, v)).is_ok());
            if ok {
                let r = &mut self.vregs[v as usize];
                (r.size, r.align) = (1, 1);
            }
        }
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
            for r in m.refs.iter().chain([&m.keeps]).filter(|r| r.vreg != NO) {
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
        // A component live into a loop (written before it, read in it) lives to its branch
        // back: the next turn reads it again. The inner loops first.
        let mut spans = self.spans;
        let spans = &mut spans[..self.nspan];
        spans.sort_unstable_by_key(|s| s.1);
        for &(s, b) in spans.iter() {
            let (s, b) = (2 * s as u32, 2 * b as u32);
            for l in live[..self.nv].iter_mut().flatten() {
                if l.0 < s && l.1 >= s {
                    l.1 = l.1.max(b);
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
            // Where a copy into it from a value already placed would copy a register onto
            // itself (`vec`'s parts, a copy before a source modifier), the most such first;
            // then the first free place.
            let mut hints = [(0u32, 0u32); 8];
            let mut nh = 0;
            for m in self.insts[..self.n].iter().filter(|m| !m.dead && m.inst.op == Op::Mov) {
                let (d, s) = (m.refs[0], m.refs[1]);
                if d.vreg as usize != v
                    || s.vreg == NO
                    || !done[s.vreg as usize]
                    || self.vregs[s.vreg as usize].fixed.is_some()
                {
                    continue;
                }
                let at = self.vregs[s.vreg as usize].phys + s.off as u32;
                let Some(base) = at.checked_sub(d.off as u32) else {
                    continue;
                };
                if base % align != 0 || base + size > TEMPS {
                    continue;
                }
                if let Some(k) = hints[..nh].iter().position(|h| h.0 == base) {
                    hints[k].1 += 1;
                } else if nh < hints.len() {
                    hints[nh] = (base, 1);
                    nh += 1;
                }
            }
            hints[..nh].sort_unstable_by_key(|h| core::cmp::Reverse(h.1));
            let hinted = hints[..nh].iter().map(|h| h.0).find(|&b| free(b));
            let base = match hinted {
                Some(b) => b,
                None => (0..TEMPS - size + 1).step_by(align as usize).find(|&b| free(b)).ok_or(Error::Registers)?,
            };
            self.vregs[v].phys = base;
            done[v] = true;
            let used = (0..size).filter(|&c| live[v][c as usize].0 != u32::MAX).max().unwrap_or(0);
            temps = temps.max(base + used + 1);
        }
        Ok(temps)
    }
}

/// −`b`, as a test's second side reads it: a constant's bits (−0.0 as 0.0, a − 0 the same
/// either way, which the hardware has), else the modifier.
fn minus(b: Src) -> Src {
    match b.base {
        Base::Float(c) => Src { base: Base::Float(c.map(|x| if x << 1 == 0 { 0 } else { x ^ 0x8000_0000 })), ..b },
        _ => Src { neg: !b.neg, ..b },
    }
}

fn dest(vreg: u16, i: u8) -> Spec {
    Spec::Dest { vreg, off: i, mask: 0, comps: 1 << i }
}

fn swizzle(s: Swizzle) -> Spec {
    Spec::Fixed(Operand::new(Bank::Swizzle, s.0 as u32), 0)
}

/// [`Builder::compile`]: single floats at even registers only, and where they may be at odd
/// ones too; the program with the fewer instructions, then temporaries (and the one that
/// encodes, if only one does).
pub(crate) fn compile(b: &Builder) -> Result<Program, Error> {
    if let Some(e) = b.error {
        return Err(e);
    }
    let better = |e: Result<Program, Error>, o: Result<Program, Error>| match (e, o) {
        (Ok(e), Ok(o)) if (o.len, o.temps) < (e.len, e.temps) => Ok(o),
        (Err(_), o @ Ok(_)) => o,
        (e, _) => e,
    };
    let (even, found) = compile_with(b, false, NO_HOISTS);
    let plain = better(even, compile_with(b, true, NO_HOISTS).0);
    if found.len == 0 {
        return plain;
    }
    // The constants loaded before the loops: as many instructions, fewer run.
    match better(compile_with(b, false, found).0, compile_with(b, true, found).0) {
        p @ Ok(_) => p,
        Err(_) => plain,
    }
}

/// The program, single floats at odd registers too if `odd`, the constants `hoist` loaded
/// before their loops; and the constants it loaded in loops.
fn compile_with(b: &Builder, odd: bool, hoist: Hoists) -> (Result<Program, Error>, Hoists) {
    let mut found = NO_HOISTS;
    let p = lower_with(b, odd, hoist, &mut found);
    (p, found)
}

fn lower_with(b: &Builder, odd: bool, hoist: Hoists, found: &mut Hoists) -> Result<Program, Error> {
    let blank = Inst::new(Op::Mov, &[]);
    let mut l = Lower {
        b,
        insts: [MInst { inst: blank, refs: [NOREF; MAX_ARGS], width: [0; MAX_ARGS], dead: false, keeps: NOREF };
            MAX_INSTS],
        ctl: (Pred::None, None),
        blocks: [(NO, 0, 0, 0); 8],
        nblock: 0,
        branches: [(0, 0); 32],
        nbranch: 0,
        loops: [(0, None, 0, 0); 8],
        nloop: 0,
        spans: [(0, 0); 16],
        nspan: 0,
        carried: [Carried { reg: NO, next: NO, start: 0, test: 0, back: 0, copies: (0, 0) }; 32],
        ncarried: 0,
        needed: [false; MAX_VALUES],
        fused: [false; MAX_VALUES],
        int: [false; MAX_VREGS],
        outermost: 0,
        hoist,
        found: NO_HOISTS,
        n: 0,
        vregs: [VReg { n: 0, size: 0, align: 1, fixed: None, phys: 0 }; MAX_VREGS],
        nv: 0,
        srcs: [None; MAX_VALUES],
        imms: [(0, NO); 16],
        nimm: 0,
        floats: [([0; 4], 0, NO); 16],
        nfloat: 0,
        parts: [(NO, 0, NO, 0, 0); 32],
        nparts: 0,
    };
    // The values the outputs need; with a loop (which its `Phi`s read), its end, and the next
    // turn's value of each `Phi` needed.
    let mut needed = [false; MAX_VALUES];
    for &(_, v) in &b.outputs[..b.outs] {
        needed[v.0 as usize] = true;
    }
    loop {
        for k in (0..b.len).rev() {
            if !needed[k] {
                continue;
            }
            let (args, n) = b.nodes[k].0.args();
            for v in &args[..n] {
                needed[v.0 as usize] = true;
            }
        }
        let mut more = false;
        for k in 0..b.len {
            let on = match b.nodes[k].0 {
                Node::Carry(p, _) => needed[p.0 as usize],
                Node::EndLoop(l, ..) => needed[l.0 as usize],
                _ => false,
            };
            if on && !needed[k] {
                needed[k] = true;
                more = true;
            }
        }
        if !more {
            break;
        }
    }
    l.needed = needed;
    if b.open != 0 {
        return Err(Error::Block);
    }
    // How often each value is read; a product read only by a sum is computed there, with it,
    // by `vmad` (which rounds the product as `vmul` and the sum as `vadd` do: measured, probes
    // 94 and 97 to 100, so the result is the same).
    let mut uses = [0u8; MAX_VALUES];
    for &(_, v) in &b.outputs[..b.outs] {
        uses[v.0 as usize] = 2;
    }
    for k in (0..b.len).filter(|&k| needed[k]) {
        let (args, n) = b.nodes[k].0.args();
        for v in &args[..n] {
            uses[v.0 as usize] = uses[v.0 as usize].saturating_add(1);
        }
    }
    for k in (0..b.len).filter(|&k| needed[k]) {
        if let Node::Float(Op::Vadd, x, y) = b.nodes[k].0 {
            for v in [x, y] {
                // The product, or its negation, read once.
                let m = match b.nodes[v.0 as usize].0 {
                    Node::Neg(m) if uses[v.0 as usize] == 1 => m,
                    _ => v,
                };
                if matches!(b.nodes[m.0 as usize].0, Node::Float(Op::Vmul, ..)) && uses[m.0 as usize] == 1 {
                    l.fused[m.0 as usize] = true;
                    break;
                }
            }
        }
    }
    for k in 0..b.len {
        if needed[k] {
            l.value(k)?;
        }
    }
    *found = l.found;
    for k in 0..l.ncarried {
        let c = l.carried[k];
        l.carry_in_place(c);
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
    // A `vec` written in place: its computed parts in place too, the last `vec` first (a part
    // that is itself a `vec` comes before it).
    for k in (0..l.nparts).rev() {
        let (d, at, v, s, e) = l.parts[k];
        if d != NO
            && let Some((bank, reg)) = l.vregs[d as usize].fixed
        {
            l.coalesce(v, Loc { bank, reg: reg + at as u32 }, (s, e));
        }
    }
    l.dead_code();
    if odd {
        l.odd_singles();
    }
    let temps = l.allocate()?;
    let mut p = Program::empty(temps);
    // Each instruction's place in the program (the dead and the copies onto themselves gone).
    let mut at = [0usize; MAX_INSTS + 1];
    let mut kept = [false; MAX_INSTS];
    let mut count = 0;
    for (j, m) in l.insts[..l.n].iter().enumerate() {
        at[j] = count;
        kept[j] = !m.dead && !l.self_copy(&l.realize(m, true));
        count += kept[j] as usize;
    }
    at[l.n] = count;
    // A sample takes its level of detail from the 2 × 2 pixels around: all four instances must
    // run it, and the instructions before it, which give the coordinates (with `.skipinv`, a
    // mipmapped texture hangs the render, measured).
    let last_sample = l.insts[..l.n].iter().enumerate().filter(|(j, m)| kept[*j] && m.inst.op == Op::Smp2d).last();
    let every_instance = last_sample.map_or(0, |(j, _)| j + 1);
    for (j, m) in l.insts[..l.n].iter().enumerate() {
        if !kept[j] {
            continue;
        }
        let mut i = l.realize(m, true);
        if j < every_instance {
            i.mods = Mods(i.mods.0 & !Mods::SKIPINV.0);
        }
        if let Some(&(_, to)) = l.branches[..l.nbranch].iter().find(|b| b.0 == j) {
            i.args[0] = Operand::imm((at[to] as i32 - at[j] as i32) as u32);
        }
        let w = encode(&i).map_err(|_| Error::Encode(i.op))?;
        p.push(i, w);
    }
    Ok(p)
}

impl Lower<'_> {
    /// A copy onto itself (copies coalesced by the allocation).
    fn self_copy(&self, i: &Inst) -> bool {
        let (d, s) = (i.args[0], i.args[1]);
        i.op == Op::Mov && i.pred == Pred::None && d.bank == s.bank && d.num == s.num && !s.neg && !s.abs
    }
}
