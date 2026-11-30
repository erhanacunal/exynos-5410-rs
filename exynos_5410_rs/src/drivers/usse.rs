//! An encoder for the few USSE instructions this code writes its own shaders with, on the
//! SGX544 (a `VEC34` core: single-precision arithmetic is the vector `vmad`, two lanes of
//! 32 bits an instruction).
//!
//! The encodings are those of `libusc`'s assembler (`UseAssembleInstruction`, run on the
//! SGX544 revision 0x73 core description): every instruction here was assembled there and
//! the words are checked below at compile time. Each instruction carries the skip-invalid flag
//! (instances that are only padding do nothing), as `libGLESv2`'s generated vertex code has it.
//! Repeats are not encoded: one instruction a register. `vpcku8f32` (with its scale flag)
//! packs four of them into bytes; the scalar `pcku8f32` is rejected on this core too.

/// A register an instruction writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dest {
    /// A temporary, r*n*.
    Temp(u32),
    /// An output, o*n* (for a vertex program, the vertex being emitted).
    Output(u32),
    /// A primary attribute, pa*n*, written over.
    Primary(u32),
}

/// A register an instruction reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Src {
    /// A temporary, r*n*.
    Temp(u32),
    /// A primary attribute, pa*n* (for a vertex program, the vertex the PDS loaded).
    Primary(u32),
}

/// The skip-invalid flag, in the second word.
const SKIP_INVALID: u32 = 0x0080_0000;

impl Dest {
    const fn number(self) -> u32 {
        match self {
            Dest::Temp(n) | Dest::Output(n) | Dest::Primary(n) => n,
        }
    }

    /// The destination bank of the second word (temporary 0, output 1, primary attribute 2).
    const fn bank(self) -> u32 {
        match self {
            Dest::Temp(_) => 0,
            Dest::Output(_) => 1,
            Dest::Primary(_) => 2,
        }
    }
}

impl Src {
    const fn number(self) -> u32 {
        match self {
            Src::Temp(n) | Src::Primary(n) => n,
        }
    }

    const fn primary(self) -> bool {
        matches!(self, Src::Primary(_))
    }
}

/// `limm dest, value`: a 32-bit immediate.
pub const fn limm(dest: Dest, value: u32) -> [u32; 2] {
    [
        (value & 0x1F_FFFF) | dest.number() << 21,
        0xFC20_0000 | SKIP_INVALID | ((value >> 21) & 0x1F) << 4 | ((value >> 26) & 0xF) << 12 | (value >> 30) << 16 | dest.bank(),
    ]
}

/// `mov dest, src`: one 32-bit register.
pub const fn mov(dest: Dest, src: Src) -> [u32; 2] {
    let bank = if src.primary() { 2 << 30 } else { 0 };
    [0x2000_0000 | bank | dest.number() << 21 | src.number() << 7, 0x5001_0008 | SKIP_INVALID | dest.bank()]
}

/// A source swizzle of `vmad`: which of the source's four components (x the register named,
/// y the next, ...) each lane reads. Only these are encodable on every source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Swizzle {
    /// Each lane its own component.
    Xyzw,
    /// Every lane x.
    Xxxx,
    /// Every lane y.
    Yyyy,
    /// Every lane z.
    Zzzz,
    /// Every lane w.
    Wwww,
}

impl Swizzle {
    /// The code `libusc` encodes it as (the same on all three sources).
    const fn code(self) -> u32 {
        match self {
            Swizzle::Xxxx => 0,
            Swizzle::Yyyy => 1,
            Swizzle::Zzzz => 2,
            Swizzle::Wwww => 3,
            Swizzle::Xyzw => 4,
        }
    }
}

/// `vmad.f32 dest.mask, a.sa, b.sb, c.sc`: per lane, dest = a × b + c, in single precision.
/// The two lanes are x (bit 0 of `mask`: register `dest`) and y (bit 1: the next one); the
/// registers are paired, so every number must be even.
pub const fn vmad(dest: Dest, mask: u32, a: (Src, Swizzle), b: (Src, Swizzle), c: (Src, Swizzle)) -> [u32; 2] {
    let (sa, sb, sc) = (a.1.code(), b.1.code(), c.1.code());
    [
        (b.0.primary() as u32) << 31
            | (c.0.primary() as u32) << 29
            | (dest.number() >> 1) << 22
            | (sb & 3) << 20
            | (sa & 3) << 18
            | (a.0.number() >> 1) << 12
            | (b.0.number() >> 1) << 6
            | c.0.number() >> 1,
        SKIP_INVALID
            | (sa >> 2) << 21
            | sc << 13
            | (sb >> 2) << 12
            | (mask & 3) << 7
            | (a.0.primary() as u32) << 2
            | dest.bank(),
    ]
}

/// `vpcku8f32.scale dest.xyzw, a, b, swizzle`: four single-precision values (x and y the
/// register pair `a`, z and w the pair `b`; even numbers) to the four bytes of `dest`, 0.0..1.0
/// scaled to 0..255. Byte *n* of `dest` takes component `swizzle[n]` (0 x .. 3 w). With
/// `end`, the program ends after it.
pub const fn vpcku8f32(dest: Dest, a: Src, b: Src, swizzle: [u32; 4], end: bool) -> [u32; 2] {
    let [s0, s1, s2, s3] = swizzle;
    [
        (a.primary() as u32) << 31
            | (b.primary() as u32) << 29
            | dest.number() << 21
            | (s3 & 3) << 19
            | (s1 & 3) << 16
            | (s2 & 3) << 14
            | 0x4_0000
            | (a.number() >> 1) << 8
            | ((s0 >> 1) & 1) << 7
            | (b.number() >> 1) << 1
            | (s0 & 1),
        0x4080_0000 | if end { 0x10_0000 } else { 0 } | 6 << 9 | 0xF << 2 | dest.bank(),
    ]
}

// What `libusc` assembles these to (flags: skip-invalid; `vmad` with its write mask).
const _: () = {
    const fn same(a: [u32; 2], b: [u32; 2]) -> bool {
        a[0] == b[0] && a[1] == b[1]
    }
    use Swizzle::*;
    assert!(same(limm(Dest::Temp(0), 0x3F00_0000), [0x0000_0000, 0xFCA0_F180]));
    assert!(same(limm(Dest::Temp(5), 0xBE80_0000), [0x00A0_0000, 0xFCA2_F140]));
    assert!(same(limm(Dest::Temp(7), 0xDEAD_BEEF), [0x00ED_BEEF, 0xFCA3_7150]));
    assert!(same(limm(Dest::Output(3), 0x3F80_0000), [0x0060_0000, 0xFCA0_F1C1]));
    assert!(same(limm(Dest::Temp(1), 0x1234_5678), [0x0034_5678, 0xFCA0_4110]));
    assert!(same(mov(Dest::Output(2), Src::Primary(2)), [0xA040_0100, 0x5081_0009]));
    assert!(same(mov(Dest::Output(0), Src::Primary(0)), [0xA000_0000, 0x5081_0009]));
    assert!(same(mov(Dest::Output(7), Src::Temp(3)), [0x20E0_0180, 0x5081_0009]));
    assert!(same(mov(Dest::Temp(6), Src::Primary(5)), [0xA0C0_0280, 0x5081_0008]));
    assert!(same(mov(Dest::Primary(3), Src::Temp(1)), [0x2060_0080, 0x5081_000A]));
    assert!(same(limm(Dest::Primary(2), 0x3F80_0000), [0x0040_0000, 0xFCA0_F1C2]));
    const XYZW: [u32; 4] = [0, 1, 2, 3];
    assert!(same(vpcku8f32(Dest::Output(0), Src::Primary(0), Src::Primary(2), XYZW, false), [0xA01D_8002, 0x4080_0C3D]));
    assert!(same(vpcku8f32(Dest::Output(0), Src::Primary(0), Src::Primary(2), XYZW, true), [0xA01D_8002, 0x4090_0C3D]));
    assert!(same(vpcku8f32(Dest::Output(0), Src::Temp(4), Src::Temp(10), XYZW, false), [0x001D_820A, 0x4080_0C3D]));
    assert!(same(vpcku8f32(Dest::Temp(3), Src::Primary(4), Src::Primary(6), XYZW, false), [0xA07D_8206, 0x4080_0C3C]));
    assert!(same(vpcku8f32(Dest::Output(0), Src::Primary(0), Src::Primary(2), [3, 2, 1, 0], false), [0xA006_4083, 0x4080_0C3D]));
    assert!(same(vpcku8f32(Dest::Output(0), Src::Primary(0), Src::Primary(2), [1, 0, 3, 2], false), [0xA014_C003, 0x4080_0C3D]));
    assert!(same(vpcku8f32(Dest::Primary(0), Src::Temp(8), Src::Temp(10), XYZW, false), [0x001D_840A, 0x4080_0C3E]));
    assert!(same(vpcku8f32(Dest::Primary(1), Src::Primary(6), Src::Temp(2), [3, 2, 1, 0], false), [0x8026_4383, 0x4080_0C3E]));
    assert!(same(vpcku8f32(Dest::Output(0), Src::Primary(0), Src::Primary(2), [2, 1, 0, 3], true), [0xA01D_0082, 0x4090_0C3D]));
    assert!(same(
        vmad(Dest::Temp(8), 3, (Src::Primary(0), Swizzle::Xyzw), (Src::Temp(0), Swizzle::Xyzw), (Src::Temp(4), Swizzle::Xyzw)),
        [0x0100_0002, 0x00A0_9184]
    ));
    assert!(same(
        vmad(Dest::Temp(10), 3, (Src::Primary(2), Swizzle::Xyzw), (Src::Temp(2), Swizzle::Xyzw), (Src::Temp(6), Swizzle::Xyzw)),
        [0x0140_1043, 0x00A0_9184]
    ));
    assert!(same(
        vmad(Dest::Primary(2), 3, (Src::Temp(0), Swizzle::Xyzw), (Src::Temp(0), Swizzle::Xyzw), (Src::Temp(0), Swizzle::Xyzw)),
        [0x0040_0000, 0x00A0_9182]
    ));
    assert!(same(
        vmad(Dest::Temp(6), 3, (Src::Temp(0), Xyzw), (Src::Primary(0), Xxxx), (Src::Temp(4), Xyzw)),
        [0x80C0_0002, 0x00A0_8180]
    ));
    assert!(same(
        vmad(Dest::Output(0), 3, (Src::Temp(2), Xyzw), (Src::Primary(0), Yyyy), (Src::Temp(6), Xyzw)),
        [0x8010_1003, 0x00A0_8181]
    ));
    assert!(same(
        vmad(Dest::Temp(2), 1, (Src::Primary(4), Zzzz), (Src::Temp(8), Wwww), (Src::Primary(2), Yyyy)),
        [0x2078_2101, 0x0080_2084]
    ));
    assert!(same(
        vmad(Dest::Output(4), 2, (Src::Temp(10), Wwww), (Src::Primary(6), Zzzz), (Src::Temp(12), Xxxx)),
        [0x80AC_50C6, 0x0080_0101]
    ));
};
