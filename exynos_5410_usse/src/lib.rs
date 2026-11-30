//! An assembler for the USSE instructions of the SGX544 (the Exynos 5410's PowerVR GPU,
//! core revision 0x73): text to machine words, and back to text.
//!
//! The instruction set is undocumented. Every encoding here is that of `libusc`'s own
//! assembler (`UseAssembleInstruction`, the stock driver's `useasm` back end), found by
//! running it under an emulator and checked against it: `tools/usse` generates random
//! instructions, assembles each here and there, and compares the words (and whether both
//! accept it). [`useasm`] gives an instruction as the `USE_INST` that assembler takes.
//!
//! [`decode`] goes back, from words to an instruction, and [`disassemble`] from a program to
//! a listing [`assemble`] takes again: each field read by the same tables, and kept only if it
//! encodes to the very same words.
//!
//! What is covered: the instructions this code writes its shaders with. [`encode`] rejects
//! anything outside that (an operand bank, a modifier, a swizzle the hardware cannot take, or
//! one not yet checked) rather than guessing.
//!
//! ```text
//!     phas #0, #0
//!     limm r0, #1.5
//!     vmad.skipinv r8.xy, pa0, -r0.xxxx, |r4|
//!     smp2d.f32 r12, pa2, sa0, drc0
//!     vpcku8f32.scale.end o0, r8, r10, xyzw
//! ```
//!
//! `no_std` and no allocator: it runs on the phone as well as on the host.

#![no_std]

mod decode;
mod encode;
mod isa;
mod text;
pub mod useasm;

pub use decode::{MAX_TARGETS, NEAR_BITS, decode, disassemble, nearest};
pub use encode::{Error, encode};
pub use isa::{
    Bank, Chan, Cond, DualOp, Format, Half, Inst, MAX_ARGS, Mods, Op, Operand, PackFormat, Pred, Role,
    SampleMode, Second, Swizzle, Test,
};
pub use text::{AsmError, assemble, parse};
