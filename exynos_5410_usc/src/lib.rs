//! A shader compiler for the SGX544 (the Exynos 5410's PowerVR GPU): a program built in
//! Rust, value by value, compiled to USSE instructions through `exynos_5410_usse`.
//!
//! ```
//! use exynos_5410_usc::{Builder, Loc, Ty};
//!
//! // A pixel program: the iterated colour (four floats in pa0..pa3) scaled and biased by
//! // uniforms, packed to bytes over pa0.
//! let mut b = Builder::new();
//! let colour = b.primary(0, Ty::Float(4));
//! let scale = b.secondary(0, Ty::Float(4));
//! let bias = b.secondary(4, Ty::Float(4));
//! let c = b.mad(colour, scale, bias);
//! let packed = b.pack_unorm8(c);
//! b.output(Loc::pa(0), packed);
//! let p = b.compile().unwrap();
//! assert_eq!(p.to_string(), "\
//! vmad.skipinv r0, pa0, sa0, sa4
//! vmad.skipinv r2, pa2, sa2, sa6
//! vpcku8f32.skipinv.scale pa0, r0, r2, xyzw
//! ");
//! ```
//!
//! What comes out is a program's body: the caller puts it after the phase instruction and
//! before the program's end, and gives the hardware the temporaries it uses
//! ([`Program::temps`]). Values are floats (one to four, a register each) or 32-bit integers;
//! inputs are read in place (primary and secondary attributes), outputs written in place.
//! Blocks ([`Builder::begin_if`]) branch over their code where their test fails; loops
//! ([`Builder::begin_loop`]) branch back to their start while their test holds.
//!
//! Programs may also be written as text ([`parse`]: the [`text`] module's syntax).
//!
//! How operations become instructions, and registers are found, is in [`lower`]'s
//! documentation (the module is private: `src/lower.rs`).
//!
//! `no_std` and no allocator: it runs on the phone as well as on the host.

#![no_std]

mod ir;
mod lower;
pub mod text;

use core::fmt;

use exynos_5410_usse::{Inst, Op};

pub use exynos_5410_usse::Cond;
pub use ir::{Builder, Loc, MAX_CARRIED, MAX_OUTPUTS, MAX_VALUES, Ty, Value};
pub use text::parse;

/// The most instructions a program has.
pub const MAX_INSTS: usize = 128;

/// Why a program does not compile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Too many values, outputs, instructions or temporaries to keep track of.
    Full,
    /// An operation on values of types it does not take.
    Type,
    /// A swizzle naming components the value does not have.
    Swizzle,
    /// Two outputs on the same registers.
    Overlap,
    /// An instruction no form of whose operands encodes (a gap of the assembler's).
    Encode(Op),
    /// More temporaries than there are.
    Registers,
    /// A block's or a loop's value used outside it (but through [`Builder::end_if`],
    /// [`Builder::end_loop`]), or an end without its start.
    Block,
    /// Text [`parse`] does not take, at this byte.
    Syntax(u32),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Error::Full => f.write_str("too many values or instructions"),
            Error::Type => f.write_str("an operation on values of the wrong type"),
            Error::Swizzle => f.write_str("a swizzle of components the value does not have"),
            Error::Overlap => f.write_str("two outputs on the same registers"),
            Error::Encode(op) => write!(f, "no form of `{}` encodes", op.name()),
            Error::Registers => f.write_str("out of temporaries"),
            Error::Block => f.write_str("a value of a block used outside it, or blocks not paired"),
            Error::Syntax(at) => write!(f, "syntax error at byte {at}"),
        }
    }
}

impl Builder {
    /// The instructions of the outputs.
    pub fn compile(&self) -> Result<Program, Error> {
        lower::compile(self)
    }
}

/// A compiled program: its instructions and their words.
#[derive(Clone)]
pub struct Program {
    insts: [Inst; MAX_INSTS],
    words: [u32; 2 * MAX_INSTS],
    len: usize,
    temps: u32,
}

impl Program {
    fn empty(temps: u32) -> Program {
        Program { insts: [Inst::new(Op::Mov, &[]); MAX_INSTS], words: [0; 2 * MAX_INSTS], len: 0, temps }
    }

    fn push(&mut self, i: Inst, w: [u32; 2]) {
        self.insts[self.len] = i;
        self.words[2 * self.len..2 * self.len + 2].copy_from_slice(&w);
        self.len += 1;
    }

    /// The instructions.
    pub fn insts(&self) -> &[Inst] {
        &self.insts[..self.len]
    }

    /// Their words, two an instruction.
    pub fn words(&self) -> &[u32] {
        &self.words[..2 * self.len]
    }

    /// The temporaries it uses: r0 up to this one, not including it.
    pub fn temps(&self) -> u32 {
        self.temps
    }
}

/// The listing, an instruction a line, as `exynos_5410_usse::assemble` takes it.
impl fmt::Display for Program {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        for i in self.insts() {
            writeln!(f, "{i}")?;
        }
        Ok(())
    }
}

impl fmt::Debug for Program {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "Program ({} temporaries)\n{self}", self.temps)
    }
}
