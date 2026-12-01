//! The program as built: values, each an operation on earlier ones, and the outputs.

use exynos_5410_usse::{Bank, Cond, Op};

use crate::Error;

/// The most values a program has.
pub const MAX_VALUES: usize = 256;
/// The most outputs.
pub const MAX_OUTPUTS: usize = 16;
/// The most values a loop carries round.
pub const MAX_CARRIED: usize = 8;

/// A value's type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ty {
    /// 1 to 4 single-precision floats, a register each.
    Float(u8),
    /// One 32-bit register: an integer, two 16-bit lanes, or packed bytes (a texel, a colour).
    Int,
}

impl Ty {
    /// The registers it takes.
    pub const fn regs(self) -> u8 {
        match self {
            Ty::Float(n) => n,
            Ty::Int => 1,
        }
    }
}

/// A value of the program being built (its index; [`Builder`] gives them out).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Value(pub(crate) u16);

/// What a builder gives out after an error: every operation on it gives it again.
const POISON: Value = Value(u16::MAX);

/// A register the program reads or writes in place: an input (a primary or secondary
/// attribute) or an output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Loc {
    pub bank: Bank,
    pub reg: u32,
}

impl Loc {
    /// pa*n*: a primary attribute (per instance: the vertex's, the pixel's iterated values).
    pub const fn pa(reg: u32) -> Loc {
        Loc { bank: Bank::Primary, reg }
    }

    /// sa*n*: a secondary attribute (per program: the uniforms, the texture state).
    pub const fn sa(reg: u32) -> Loc {
        Loc { bank: Bank::Secondary, reg }
    }

    /// o*n*: an output (a vertex program's vertex).
    pub const fn o(reg: u32) -> Loc {
        Loc { bank: Bank::Output, reg }
    }
}

/// An operation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Node {
    /// Read in place.
    Input(Loc),
    /// Up to four floats, as bits (so that 0.0 and −0.0 stay two values).
    ConstF([u32; 4]),
    /// 32 bits.
    ConstI(u32),
    /// Components picked (0 x .. 3 w), as many as the type has.
    Swizzle(Value, [u8; 4]),
    Neg(Value),
    Abs(Value),
    /// `vadd`, `vmul`, `vmin`, `vmax`, componentwise.
    Float(Op, Value, Value),
    /// a × b + c.
    Mad(Value, Value, Value),
    /// The dot product of two vectors of three or four floats (`vdp3`, `vdp4`): the products
    /// not rounded, the sum rounded once.
    Dot(Value, Value),
    /// x − floor(x).
    Frac(Value),
    /// `vrcp`, `vrsq`, `vlog`, `vexp`, a component at a time.
    Complex(Op, Value),
    /// Floats put together, in order (`count` of the four).
    Vec([Value; 4], u8),
    /// Four bytes to four floats in 0.0..1.0.
    Unpack(Value),
    /// Four floats in 0.0..1.0 to four bytes (rounded, clamped).
    Pack(Value),
    /// A 2D texture sampled at the coordinates, with the state at the secondary attribute
    /// given: the texel as the surface packs it.
    Sample2d(Value, u32),
    /// The bitwise instructions and the 16-bit lanes' `iaddu16`, `isubu16`, `imulu16`.
    Int(Op, Value, Value),
    /// `then` where a − b meets the condition, else `else`: a and b single floats.
    Select(Cond, Value, Value, Value, Value),
    /// The start of a block that runs only where a − b meets the condition.
    If(Cond, Value, Value),
    /// The start of the `If`'s else block, which runs where it does not.
    Else(Value),
    /// The end of the blocks that start at the `If` (or its `Else`, which then it names): the
    /// then block's value where it ran, else the else block's (or a value from before).
    EndIf(Value, Value, Value),
    /// The start of a loop's body, which runs a turn at a time. With a test (`true`), only if
    /// a − b meets the condition (else no turn).
    Loop(Cond, Value, Value, bool),
    /// A value carried round the `Loop`: the initial value on the first turn, then the
    /// `Carry`'s of the turn before.
    Phi(Value, Value),
    /// The value the `Phi` takes on the next turn.
    Carry(Value, Value),
    /// The end of the `Loop`'s body: another turn where a − b meets the condition.
    EndLoop(Value, Cond, Value, Value),
    /// The `Phi`'s value after the loop: the last turn's `Carry` (the initial value if no turn
    /// ran).
    After(Value),
}

impl Node {
    /// The values it reads, and how many.
    pub(crate) fn args(self) -> ([Value; 4], usize) {
        let p = POISON;
        match self {
            Node::Input(_) | Node::ConstF(_) | Node::ConstI(_) | Node::Loop(.., false) => ([p; 4], 0),
            Node::Loop(_, a, b, true) => ([a, b, p, p], 2),
            Node::Phi(l, a) | Node::Carry(l, a) => ([l, a, p, p], 2),
            Node::EndLoop(l, _, a, b) => ([l, a, b, p], 3),
            Node::After(a) => ([a, p, p, p], 1),
            Node::Swizzle(a, _) | Node::Neg(a) | Node::Abs(a) | Node::Frac(a) | Node::Complex(_, a) => {
                ([a, p, p, p], 1)
            }
            Node::Unpack(a) | Node::Pack(a) | Node::Sample2d(a, _) | Node::Else(a) => ([a, p, p, p], 1),
            Node::Float(_, a, b) | Node::Int(_, a, b) | Node::If(_, a, b) | Node::Dot(a, b) => ([a, b, p, p], 2),
            Node::Mad(a, b, c) | Node::EndIf(a, b, c) => ([a, b, c, p], 3),
            Node::Select(_, a, b, c, d) => ([a, b, c, d], 4),
            Node::Vec(v, n) => (v, n as usize),
        }
    }
}

/// Builds a program: each method adds a value, from earlier ones, and gives it back;
/// [`Builder::output`] writes one out; [`Builder::compile`] makes the instructions.
///
/// A mistake (types that do not fit, too many values) is kept and returned by `compile`;
/// meanwhile the methods go on giving values, so a program reads straight through.
#[derive(Clone)]
pub struct Builder {
    pub(crate) nodes: [(Node, Ty); MAX_VALUES],
    pub(crate) len: usize,
    pub(crate) outputs: [(Loc, Value); MAX_OUTPUTS],
    pub(crate) outs: usize,
    pub(crate) error: Option<Error>,
    /// Each value's block: its `If` (`Else`, `Loop`) + 1, 0 outside every block.
    pub(crate) scope: [u16; MAX_VALUES],
    /// The block being built.
    pub(crate) open: u16,
}

impl Default for Builder {
    fn default() -> Self {
        Self::new()
    }
}

impl Builder {
    pub const fn new() -> Builder {
        Builder {
            nodes: [(Node::ConstI(0), Ty::Int); MAX_VALUES],
            len: 0,
            outputs: [(Loc::o(0), POISON); MAX_OUTPUTS],
            outs: 0,
            scope: [0; MAX_VALUES],
            open: 0,
            error: None,
        }
    }

    /// The first mistake, if there was one.
    pub fn error(&self) -> Option<Error> {
        self.error
    }

    /// `v`'s type (`None` after a mistake).
    pub fn ty(&self, v: Value) -> Option<Ty> {
        if (v.0 as usize) < self.len { Some(self.nodes[v.0 as usize].1) } else { None }
    }

    /// Whether `v` may be read in block `block` (its opening node + 1; 0 outside every block):
    /// `v` is of it or of a block it is in.
    fn visible(&self, v: Value, block: u16) -> bool {
        let Some(&s) = self.scope.get(v.0 as usize) else { return false };
        let mut b = block;
        loop {
            if b == s {
                return true;
            }
            if b == 0 {
                return false;
            }
            b = self.scope[b as usize - 1];
        }
    }

    fn fail(&mut self, e: Error) -> Value {
        self.error.get_or_insert(e);
        POISON
    }

    fn push(&mut self, node: Node, ty: Ty) -> Value {
        if self.error.is_some() {
            return POISON;
        }
        // A value of a block only in it and the blocks in it (`end_if` checks its own).
        let (args, n) = node.args();
        let reads = if let Node::EndIf(..) | Node::Else(_) | Node::After(_) = node { &args[..0] } else { &args[..n] };
        if reads.iter().any(|&v| !self.visible(v, self.open)) {
            return self.fail(Error::Block);
        }
        // The same operation on the same values is the same value (constants shared,
        // `floor` and `fract` of one value computing it once; in a loop, one from before it,
        // computed once), but one of a block outside it, and a block's or a loop's parts.
        let open = self.open;
        let fresh = matches!(
            node,
            Node::If(..)
                | Node::Else(_)
                | Node::EndIf(..)
                | Node::Loop(..)
                | Node::Phi(..)
                | Node::Carry(..)
                | Node::EndLoop(..)
                | Node::After(_)
        );
        if !fresh
            && let Some(k) = (0..self.len).find(|&k| self.nodes[k] == (node, ty) && self.visible(Value(k as u16), open))
        {
            return Value(k as u16);
        }
        if self.len == MAX_VALUES {
            return self.fail(Error::Full);
        }
        self.nodes[self.len] = (node, ty);
        self.scope[self.len] = open;
        self.len += 1;
        Value(self.len as u16 - 1)
    }

    /// The floats of `v` (`None` if it is not floats).
    fn floats(&self, v: Value) -> Option<u8> {
        match self.ty(v)? {
            Ty::Float(n) => Some(n),
            Ty::Int => None,
        }
    }

    // Inputs and constants.

    /// `ty` read in place at `loc` (a float vector from an even register: it is read as
    /// register pairs).
    pub fn input(&mut self, loc: Loc, ty: Ty) -> Value {
        if let Ty::Float(n) = ty
            && !(1..=4).contains(&n)
        {
            return self.fail(Error::Type);
        }
        self.push(Node::Input(loc), ty)
    }

    /// `ty` in the primary attributes from pa`reg`.
    pub fn primary(&mut self, reg: u32, ty: Ty) -> Value {
        self.input(Loc::pa(reg), ty)
    }

    /// `ty` in the secondary attributes from sa`reg` (a uniform).
    pub fn secondary(&mut self, reg: u32, ty: Ty) -> Value {
        self.input(Loc::sa(reg), ty)
    }

    /// Up to four floats.
    pub fn float(&mut self, v: &[f32]) -> Value {
        if !(1..=4).contains(&v.len()) {
            return self.fail(Error::Type);
        }
        let mut c = [0; 4];
        for (c, v) in c.iter_mut().zip(v) {
            *c = v.to_bits();
        }
        self.push(Node::ConstF(c), Ty::Float(v.len() as u8))
    }

    /// 32 bits.
    pub fn int(&mut self, v: u32) -> Value {
        self.push(Node::ConstI(v), Ty::Int)
    }

    /// `v`'s integer if it is an integer constant.
    pub(crate) fn int_value(&self, v: Value) -> Option<u32> {
        match self.nodes.get(v.0 as usize)?.0 {
            Node::ConstI(x) if (v.0 as usize) < self.len => Some(x),
            _ => None,
        }
    }

    // Components.

    /// The components of `v` named by `s` (`x y z w`, or `r g b a`), one to four of them.
    pub fn swizzle(&mut self, v: Value, s: &str) -> Value {
        let Some(n) = self.floats(v) else {
            return self.fail(Error::Type);
        };
        let b = s.as_bytes();
        if !(1..=4).contains(&b.len()) {
            return self.fail(Error::Swizzle);
        }
        let mut sel = [0u8; 4];
        for (k, c) in b.iter().enumerate() {
            let i = match c {
                b'x' | b'r' => 0,
                b'y' | b'g' => 1,
                b'z' | b'b' => 2,
                b'w' | b'a' => 3,
                _ => return self.fail(Error::Swizzle),
            };
            if i >= n {
                return self.fail(Error::Swizzle);
            }
            sel[k] = i;
        }
        self.push(Node::Swizzle(v, sel), Ty::Float(b.len() as u8))
    }

    /// Component `i` of `v`.
    pub fn comp(&mut self, v: Value, i: u8) -> Value {
        match self.floats(v) {
            Some(n) if i < n => self.push(Node::Swizzle(v, [i, 0, 0, 0]), Ty::Float(1)),
            _ => self.fail(Error::Type),
        }
    }

    /// Floats put together: `vec(&[xy, z, w])` (four at most).
    pub fn vec(&mut self, parts: &[Value]) -> Value {
        let mut n = 0;
        let mut p = [POISON; 4];
        for (k, &v) in parts.iter().enumerate() {
            match self.floats(v) {
                Some(m) if k < 4 => {
                    n += m;
                    p[k] = v;
                }
                _ => return self.fail(Error::Type),
            }
        }
        if !(1..=4).contains(&n) {
            return self.fail(Error::Type);
        }
        self.push(Node::Vec(p, parts.len() as u8), Ty::Float(n))
    }

    // Float arithmetic: componentwise, and a single float with a vector applies to each
    // component.

    /// The result type of a componentwise operation on `a` and `b`.
    fn pair(&self, a: Value, b: Value) -> Option<Ty> {
        widen(self.floats(a)?, self.floats(b)?).map(Ty::Float)
    }

    fn float_op(&mut self, op: Op, a: Value, b: Value) -> Value {
        match self.pair(a, b) {
            Some(t) => self.push(Node::Float(op, a, b), t),
            None => self.fail(Error::Type),
        }
    }

    pub fn add(&mut self, a: Value, b: Value) -> Value {
        self.float_op(Op::Vadd, a, b)
    }

    pub fn sub(&mut self, a: Value, b: Value) -> Value {
        let nb = self.neg(b);
        self.add(a, nb)
    }

    pub fn mul(&mut self, a: Value, b: Value) -> Value {
        self.float_op(Op::Vmul, a, b)
    }

    pub fn min(&mut self, a: Value, b: Value) -> Value {
        self.float_op(Op::Vmin, a, b)
    }

    pub fn max(&mut self, a: Value, b: Value) -> Value {
        self.float_op(Op::Vmax, a, b)
    }

    /// a × b + c.
    pub fn mad(&mut self, a: Value, b: Value, c: Value) -> Value {
        let t = match (self.pair(a, b), self.floats(c)) {
            (Some(Ty::Float(n)), Some(m)) => widen(n, m),
            _ => None,
        };
        match t {
            Some(n) => self.push(Node::Mad(a, b, c), Ty::Float(n)),
            None => self.fail(Error::Type),
        }
    }

    pub fn neg(&mut self, v: Value) -> Value {
        match self.ty(v) {
            Some(t @ Ty::Float(_)) => self.push(Node::Neg(v), t),
            _ => self.fail(Error::Type),
        }
    }

    pub fn abs(&mut self, v: Value) -> Value {
        match self.ty(v) {
            Some(t @ Ty::Float(_)) => self.push(Node::Abs(v), t),
            _ => self.fail(Error::Type),
        }
    }

    /// x − floor(x).
    pub fn fract(&mut self, v: Value) -> Value {
        match self.ty(v) {
            Some(t @ Ty::Float(_)) => self.push(Node::Frac(v), t),
            _ => self.fail(Error::Type),
        }
    }

    pub fn floor(&mut self, v: Value) -> Value {
        let f = self.fract(v);
        self.sub(v, f)
    }

    fn complex(&mut self, op: Op, v: Value) -> Value {
        match self.ty(v) {
            Some(t @ Ty::Float(_)) => self.push(Node::Complex(op, v), t),
            _ => self.fail(Error::Type),
        }
    }

    /// 1 / x.
    pub fn rcp(&mut self, v: Value) -> Value {
        self.complex(Op::Vrcp, v)
    }

    /// 1 / √x.
    pub fn rsq(&mut self, v: Value) -> Value {
        self.complex(Op::Vrsq, v)
    }

    /// √x, as x × (1 / √x) (0 for 0 only if `vrsq` gives a finite result there).
    pub fn sqrt(&mut self, v: Value) -> Value {
        let r = self.rsq(v);
        self.mul(v, r)
    }

    pub fn log2(&mut self, v: Value) -> Value {
        self.complex(Op::Vlog, v)
    }

    pub fn exp2(&mut self, v: Value) -> Value {
        self.complex(Op::Vexp, v)
    }

    /// The sum of the components.
    pub fn sum(&mut self, v: Value) -> Value {
        match self.floats(v) {
            Some(1) => v,
            Some(2) => {
                let (x, y) = (self.comp(v, 0), self.comp(v, 1));
                self.add(x, y)
            }
            Some(3) => {
                let (xy, z) = (self.swizzle(v, "xy"), self.comp(v, 2));
                let s = self.sum(xy);
                self.add(s, z)
            }
            Some(_) => {
                let (xy, zw) = (self.swizzle(v, "xy"), self.swizzle(v, "zw"));
                let s = self.add(xy, zw);
                self.sum(s)
            }
            None => self.fail(Error::Type),
        }
    }

    /// The dot product: of three or four floats each, by `vdp` (the products not rounded,
    /// the sum rounded once, ties up: it may differ from [`mul`](Self::mul) then
    /// [`sum`](Self::sum) in the last bit); else the products summed.
    pub fn dot(&mut self, a: Value, b: Value) -> Value {
        match (self.floats(a), self.floats(b)) {
            (Some(n @ (3 | 4)), Some(m)) if n == m => self.push(Node::Dot(a, b), Ty::Float(1)),
            _ => {
                let p = self.mul(a, b);
                self.sum(p)
            }
        }
    }

    /// The vector scaled to length 1.
    pub fn normalize(&mut self, v: Value) -> Value {
        let d = self.dot(v, v);
        let r = self.rsq(d);
        self.mul(v, r)
    }

    // Comparisons.

    /// `then` where `a` − `b` meets `cond` (`Cond::Lt`: a < b), else `otherwise`; `a` and `b`
    /// single floats, `then` and `otherwise` of one type, which the result has.
    pub fn select(&mut self, cond: Cond, a: Value, b: Value, then: Value, otherwise: Value) -> Value {
        match (self.ty(a), self.ty(b), self.ty(then), self.ty(otherwise)) {
            (Some(Ty::Float(1)), Some(Ty::Float(1)), Some(t), Some(e)) if t == e => {
                self.push(Node::Select(cond, a, b, then, otherwise), t)
            }
            _ => self.fail(Error::Type),
        }
    }

    /// Starts a block: the values made until [`Builder::end_if`] (or [`Builder::begin_else`])
    /// are computed only where `a` − `b` meets `cond` (a branch over them elsewhere; `a`, `b`
    /// single floats). Its values may be read only in it (and the blocks in it), and by
    /// `end_if`. Blocks may be in blocks.
    pub fn begin_if(&mut self, cond: Cond, a: Value, b: Value) {
        match (self.ty(a), self.ty(b)) {
            (Some(Ty::Float(1)), Some(Ty::Float(1))) => {
                let v = self.push(Node::If(cond, a, b), Ty::Int);
                if v != POISON {
                    self.open = v.0 + 1;
                }
            }
            _ => {
                self.fail(Error::Type);
            }
        }
    }

    /// Ends the block [`Builder::begin_if`] started and starts its else block: the values made
    /// until [`Builder::end_if`] are computed only where the test fails.
    pub fn begin_else(&mut self) {
        let start = self.open.wrapping_sub(1) as usize;
        if self.open == 0 || !matches!(self.nodes[start].0, Node::If(..)) {
            self.fail(Error::Block);
            return;
        }
        // Of the block the `If` is in.
        self.open = self.scope[start];
        let v = self.push(Node::Else(Value(start as u16)), Ty::Int);
        if v != POISON {
            self.open = v.0 + 1;
        }
    }

    /// Ends the block: `then` (of the then block, or from before it) where the test held, else
    /// `otherwise` (of the else block, or from before the `if`), of one type.
    pub fn end_if(&mut self, then: Value, otherwise: Value) -> Value {
        if self.open == 0 {
            return self.fail(Error::Block);
        }
        let opener = Value(self.open - 1);
        let (start, other) = match self.nodes[opener.0 as usize].0 {
            Node::If(..) => (opener, self.scope[opener.0 as usize]),
            Node::Else(s) => (s, self.open),
            _ => return self.fail(Error::Block),
        };
        if !self.visible(then, start.0 + 1) || !self.visible(otherwise, other) {
            return self.fail(Error::Block);
        }
        let t = match (self.ty(then), self.ty(otherwise)) {
            (Some(t), Some(e)) if t == e => t,
            _ => return self.fail(Error::Type),
        };
        self.open = self.scope[start.0 as usize];
        self.push(Node::EndIf(opener, then, otherwise), t)
    }

    /// Starts a loop, whose body (the values made until [`Builder::end_loop`]) runs at least
    /// once: `init` the values it carries round, `turn` (as many) given their values on each
    /// turn. Its values may be read only in it (and the blocks and loops in it), and by
    /// `end_loop`; loops may be in loops and blocks, blocks in loops.
    pub fn begin_loop(&mut self, init: &[Value], turn: &mut [Value]) {
        self.open_loop(None, init, turn);
    }

    /// As [`Builder::begin_loop`], but the loop runs no turn unless `a` − `b` meets `cond` (a
    /// `while` loop: [`Builder::end_loop`] tests the same on the turn's values).
    pub fn begin_while(&mut self, cond: Cond, a: Value, b: Value, init: &[Value], turn: &mut [Value]) {
        self.open_loop(Some((cond, a, b)), init, turn);
    }

    fn open_loop(&mut self, test: Option<(Cond, Value, Value)>, init: &[Value], turn: &mut [Value]) {
        turn.fill(POISON);
        if init.len() > MAX_CARRIED {
            self.fail(Error::Full);
            return;
        }
        if init.len() != turn.len() || init.iter().any(|&v| self.ty(v).is_none()) {
            self.fail(Error::Type);
            return;
        }
        let (cond, a, b, tested) = match test {
            Some((c, a, b)) if self.ty(a) == Some(Ty::Float(1)) && self.ty(b) == Some(Ty::Float(1)) => (c, a, b, true),
            Some(_) => {
                self.fail(Error::Type);
                return;
            }
            None => (Cond::Ne, POISON, POISON, false),
        };
        let l = self.push(Node::Loop(cond, a, b, tested), Ty::Int);
        if l == POISON {
            return;
        }
        self.open = l.0 + 1;
        for (t, &v) in turn.iter_mut().zip(init) {
            let ty = self.nodes[v.0 as usize].1;
            *t = self.push(Node::Phi(l, v), ty);
        }
    }

    /// Ends the loop: `next` the values carried to the next turn (as `begin_loop`'s `init`, of
    /// their types), and another turn where `a` − `b` meets `cond` (single floats of the
    /// loop). `after` (as many) is given the values after the loop: the last turn's `next` (or
    /// `init`, if no turn ran).
    pub fn end_loop(&mut self, cond: Cond, a: Value, b: Value, next: &[Value], after: &mut [Value]) {
        after.fill(POISON);
        if self.error.is_some() {
            return;
        }
        let l = Value(self.open.wrapping_sub(1));
        if self.open == 0 || !matches!(self.nodes[l.0 as usize].0, Node::Loop(..)) {
            self.fail(Error::Block);
            return;
        }
        let first = l.0 as usize + 1;
        let phis = (first..self.len).take_while(|&k| matches!(self.nodes[k].0, Node::Phi(m, _) if m == l)).count();
        let (fa, fb) = (self.ty(a) == Some(Ty::Float(1)), self.ty(b) == Some(Ty::Float(1)));
        if next.len() != phis
            || after.len() != phis
            || !fa
            || !fb
            || next.iter().enumerate().any(|(j, &v)| self.ty(v) != Some(self.nodes[first + j].1))
        {
            self.fail(Error::Type);
            return;
        }
        for (j, &v) in next.iter().enumerate() {
            self.push(Node::Carry(Value((first + j) as u16), v), Ty::Int);
        }
        self.push(Node::EndLoop(l, cond, a, b), Ty::Int);
        self.open = self.scope[l.0 as usize];
        for (j, x) in after.iter_mut().enumerate() {
            *x = self.push(Node::After(Value((first + j) as u16)), self.nodes[first + j].1);
        }
    }

    /// 1.0 where `a` < `b`, else 0.0 (single floats).
    pub fn less(&mut self, a: Value, b: Value) -> Value {
        let (one, zero) = (self.float(&[1.0]), self.float(&[0.0]));
        self.select(Cond::Lt, a, b, one, zero)
    }

    /// a + (b − a) × t.
    pub fn mix(&mut self, a: Value, b: Value, t: Value) -> Value {
        let d = self.sub(b, a);
        self.mad(d, t, a)
    }

    /// `v` between `lo` and `hi`.
    pub fn clamp(&mut self, v: Value, lo: Value, hi: Value) -> Value {
        let m = self.max(v, lo);
        self.min(m, hi)
    }

    // Bytes and textures.

    /// Four bytes (a texel, a packed colour) to four floats in 0.0..1.0.
    pub fn unpack_unorm8(&mut self, v: Value) -> Value {
        match self.ty(v) {
            Some(Ty::Int) => self.push(Node::Unpack(v), Ty::Float(4)),
            _ => self.fail(Error::Type),
        }
    }

    /// Four floats to four bytes, 0.0..1.0 to 0..255, rounded to the nearest and clamped.
    pub fn pack_unorm8(&mut self, v: Value) -> Value {
        match self.ty(v) {
            Some(Ty::Float(4)) => self.push(Node::Pack(v), Ty::Int),
            _ => self.fail(Error::Type),
        }
    }

    /// A 2D texture at `coord` (two floats), its state (the TAG's four words) at sa`state`:
    /// the texel as the surface packs it.
    pub fn sample2d(&mut self, coord: Value, state: u32) -> Value {
        match self.ty(coord) {
            Some(Ty::Float(2)) => self.push(Node::Sample2d(coord, state), Ty::Int),
            _ => self.fail(Error::Type),
        }
    }

    // Integers.

    fn int_op(&mut self, op: Op, a: Value, b: Value) -> Value {
        match (self.ty(a), self.ty(b)) {
            (Some(Ty::Int), Some(Ty::Int)) => self.push(Node::Int(op, a, b), Ty::Int),
            _ => self.fail(Error::Type),
        }
    }

    pub fn and(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::And, a, b)
    }

    pub fn or(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Or, a, b)
    }

    pub fn xor(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Xor, a, b)
    }

    pub fn not(&mut self, a: Value) -> Value {
        let m = self.int(!0);
        self.xor(a, m)
    }

    /// a << b.
    pub fn shl(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Shl, a, b)
    }

    /// a >> b, zeros in.
    pub fn shr(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Shr, a, b)
    }

    /// a >> b, the sign in.
    pub fn asr(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Asr, a, b)
    }

    /// a rotated left by b.
    pub fn rol(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Rol, a, b)
    }

    /// a + b in two 16-bit lanes (no carry between them).
    pub fn add16(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Iaddu16, a, b)
    }

    /// a − b in two 16-bit lanes.
    pub fn sub16(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Isubu16, a, b)
    }

    /// a × b in two 16-bit lanes.
    pub fn mul16(&mut self, a: Value, b: Value) -> Value {
        self.int_op(Op::Imulu16, a, b)
    }

    // Outputs.

    /// Writes `v` to `loc` (and the registers after it, a float a register) when the
    /// program ends. Outputs may not overlap.
    pub fn output(&mut self, loc: Loc, v: Value) {
        let Some(t) = self.ty(v) else {
            self.fail(Error::Type);
            return;
        };
        if self.scope[v.0 as usize] != 0 {
            self.fail(Error::Block);
            return;
        }
        let n = t.regs() as u32;
        for &(l, w) in &self.outputs[..self.outs] {
            let m = self.ty(w).map_or(1, |t| t.regs() as u32);
            if l.bank == loc.bank && l.reg < loc.reg + n && loc.reg < l.reg + m {
                self.fail(Error::Overlap);
                return;
            }
        }
        if self.outs == MAX_OUTPUTS {
            self.fail(Error::Full);
            return;
        }
        self.outputs[self.outs] = (loc, v);
        self.outs += 1;
    }
}

/// The floats of a componentwise result from `n` and `m`: the same, or one of them single.
fn widen(n: u8, m: u8) -> Option<u8> {
    if n == m || m == 1 || n == 1 { Some(n.max(m)) } else { None }
}
