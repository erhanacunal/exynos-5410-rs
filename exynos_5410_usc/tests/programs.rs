//! Programs built here against the hand-written ones `sgx_render` runs on the GPU (their
//! text copied from there): the same instructions, word for word, where the compiler should
//! find them; and listings of what it makes of the rest.
//!
//!     cargo test -p exynos_5410_usc --target host-tuple

use exynos_5410_usc::{Builder, Error, Loc, Program, Ty};
use exynos_5410_usse::{Cond, assemble};

fn compile(b: &Builder) -> Program {
    b.compile().unwrap_or_else(|e| panic!("{e}"))
}

/// `p` is `text`, word for word.
fn same(p: &Program, text: &str) {
    let mut w = [0; 256];
    let n = assemble(text, &mut w).unwrap();
    assert_eq!(p.words(), &w[..n], "\n{p}\nagainst\n{text}");
}

fn listing(p: &Program, text: &str) {
    assert_eq!(p.to_string(), text, "\n{p}");
}

/// `sgx_render`'s `COLOUR_PIXEL_CORE`.
#[test]
fn colour_affine() {
    let mut b = Builder::new();
    let colour = b.primary(0, Ty::Float(4));
    let scale = b.secondary(0, Ty::Float(4));
    let bias = b.secondary(4, Ty::Float(4));
    let c = b.mad(colour, scale, bias);
    let packed = b.pack_unorm8(c);
    b.output(Loc::pa(0), packed);
    let p = compile(&b);
    same(
        &p,
        "
    vmad.skipinv r0.xy, pa0, sa0, sa4
    vmad.skipinv r2.xy, pa2, sa2, sa6
    vpcku8f32.skipinv.scale pa0, r0, r2, xyzw
",
    );
    assert_eq!(p.temps(), 4);
}

/// `TEXTURE_PIXEL_CORE`: the texel over the coordinates; the sample without `.skipinv` (every
/// instance runs it: the level of detail comes from the 2 × 2 pixels around).
#[test]
fn texture() {
    let mut b = Builder::new();
    let uv = b.primary(0, Ty::Float(2));
    let texel = b.sample2d(uv, 0);
    b.output(Loc::pa(0), texel);
    let p = compile(&b);
    same(
        &p,
        "
    smp2d pa0, pa0, sa0, drc0
    wdf drc0
",
    );
    assert_eq!(p.temps(), 0);
}

/// `TRANSFORM_VERTEX_CORE`: x' = column 0 · x + column 1 · y + offset, z through.
#[test]
fn transform_vertex() {
    let mut b = Builder::new();
    let pos = b.primary(0, Ty::Float(3));
    let col0 = b.secondary(0, Ty::Float(2));
    let col1 = b.secondary(2, Ty::Float(2));
    let offset = b.secondary(4, Ty::Float(2));
    let x = b.comp(pos, 0);
    let y = b.comp(pos, 1);
    let z = b.comp(pos, 2);
    let t = b.mad(x, col0, offset);
    let xy = b.mad(y, col1, t);
    b.output(Loc::o(0), xy);
    b.output(Loc::o(2), z);
    same(
        &compile(&b),
        "
    vmad.skipinv r0.xy, pa0.xxxx, sa0, sa4
    vmad.skipinv o0.xy, pa0.yyyy, sa2, r0
    mov.skipinv o2, pa2
",
    );
}

/// `MODULATE_PIXEL_CORE`: the texel's bytes as floats times the colour. The same
/// instructions; the product goes to r0..r3, which the texel has left by then.
#[test]
fn modulate() {
    let mut b = Builder::new();
    let colour = b.primary(0, Ty::Float(4));
    let uv = b.primary(4, Ty::Float(2));
    let texel = b.sample2d(uv, 0);
    let t = b.unpack_unorm8(texel);
    let c = b.mul(t, colour);
    let packed = b.pack_unorm8(c);
    b.output(Loc::pa(0), packed);
    let p = compile(&b);
    listing(
        &p,
        "\
smp2d r0, pa4, sa0, drc0
wdf drc0
vpckf32u8.skipinv.scale r2, r0, xyzw
vpckf32u8.skipinv.scale r4, r0, zwzw
vmul.skipinv r0, r2, pa0
vmul.skipinv r2, r4, pa2
vpcku8f32.skipinv.scale pa0, r0, r2, xyzw
",
    );
    assert_eq!(p.temps(), 6);
}

/// Integer instructions with immediates, and a constant that does not fit one.
#[test]
fn bitwise() {
    let mut b = Builder::new();
    let c = b.primary(0, Ty::Int);
    let eight = b.int(8);
    let s = b.shl(c, eight);
    let mask = b.int(0x1234_5678);
    let m = b.and(mask, s);
    let n = b.not(m);
    b.output(Loc::pa(0), n);
    listing(
        &compile(&b),
        "\
shl.skipinv r0, pa0, #8
limm.skipinv r1, #0x12345678
and.skipinv r0, r1, r0
xor.skipinv pa0, r0, #0xffffffff
",
    );
}

/// A subtraction: `vadd` negates only its first source, so the sources trade places.
#[test]
fn sub() {
    let mut b = Builder::new();
    let a = b.primary(0, Ty::Float(2));
    let c = b.primary(2, Ty::Float(2));
    let d = b.sub(a, c);
    b.output(Loc::o(0), d);
    listing(&compile(&b), "vadd.skipinv o0, -pa2, pa0\n");
}

/// A dot product and a reciprocal: lanes summed through swizzles, a component at a time.
#[test]
fn dot_rcp() {
    let mut b = Builder::new();
    let a = b.primary(0, Ty::Float(4));
    let c = b.secondary(0, Ty::Float(4));
    let d = b.dot(a, c);
    let r = b.rcp(d);
    b.output(Loc::o(0), r);
    let p = compile(&b);
    std::println!("{p:?}");
    let mut w = [0; 64];
    assert_eq!(assemble(&p.to_string(), &mut w).unwrap() * 1, p.words().len());
}

/// Constants, a secondary attribute as vmad's first source (it takes only temporaries and
/// primaries: the sources trade places), and one it has to copy.
#[test]
fn constants_and_copies() {
    let mut b = Builder::new();
    let a = b.secondary(0, Ty::Float(2));
    let c = b.primary(0, Ty::Float(2));
    let half = b.float(&[0.5, 0.25]);
    let m = b.mad(a, c, half);
    let s2 = b.secondary(2, Ty::Float(2));
    let m2 = b.mad(a, s2, m);
    b.output(Loc::o(0), m2);
    let p = compile(&b);
    std::println!("{p:?}");
}

#[test]
fn errors() {
    let mut b = Builder::new();
    let a = b.primary(0, Ty::Float(4));
    let c = b.primary(4, Ty::Float(2));
    let d = b.add(a, c);
    b.output(Loc::o(0), d);
    assert_eq!(b.compile().unwrap_err(), Error::Type);

    let mut b = Builder::new();
    let a = b.primary(0, Ty::Float(2));
    let s = b.swizzle(a, "xz");
    b.output(Loc::o(0), s);
    assert_eq!(b.compile().unwrap_err(), Error::Swizzle);

    let mut b = Builder::new();
    let a = b.primary(0, Ty::Float(2));
    b.output(Loc::o(0), a);
    b.output(Loc::o(1), a);
    assert_eq!(b.compile().unwrap_err(), Error::Overlap);
}

/// Three floats (the last lane alone), a vector put together, a normalisation.
#[test]
fn vec3() {
    let mut b = Builder::new();
    let n = b.primary(0, Ty::Float(3));
    let u = b.normalize(n);
    let one = b.float(&[1.0]);
    let zyx = b.swizzle(u, "zyx");
    let v = b.vec(&[zyx, one]);
    let a = b.abs(v);
    b.output(Loc::o(0), a);
    let p = compile(&b);
    std::println!("{p:?}");
    let mut w = [0; 256];
    assert_eq!(assemble(&p.to_string(), &mut w).unwrap(), p.words().len());
    assert_eq!(&w[..p.words().len()], p.words());
}

/// Components read in place four registers wide, and swizzles no table has (copied).
#[test]
fn wide_swizzles() {
    let mut b = Builder::new();
    let a = b.float(&[2.0, 3.0, 5.0, 7.0]);
    let c = b.float(&[11.0, 13.0]);
    let xz = b.swizzle(a, "xz");
    let wy = b.swizzle(a, "wy");
    let m = b.mad(xz, c, wy);
    b.output(Loc::o(0), m);
    let p = compile(&b);
    std::println!("{p:?}");
}

/// Constants: folded where both sides are (one IEEE operation a component), read from the
/// hardware's table where a pair has the values (`c12` is 0.5, 0.25; `mov c2` 1.0), loaded
/// otherwise, and only the lanes used.
#[test]
fn constants() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(2));
    let k = b.float(&[0.25, 0.25]);
    let two = b.float(&[2.0]);
    let half = b.mul(k, two); // folded: 0.5, 0.5
    let m = b.mad(x, half, k);
    let odd = b.float(&[3.0, 0.375]);
    let s = b.add(m, odd);
    let one = b.float(&[1.0]);
    let neg = b.neg(one);
    let v = b.vec(&[s, neg, one]);
    b.output(Loc::o(0), v);
    listing(
        &compile(&b),
        "\
vmad.skipinv r0, pa0, c12.xxxx, c12.yyyy
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3ec00000
vadd.skipinv o0, r0, r2
limm.skipinv o2, #0xbf800000
mov.skipinv o3, c2
",
    );
}

/// Of a commutative instruction's two orders, the one with fewer sources to copy: `vadd`
/// negates only its first, and a constant fits only its second here.
#[test]
fn fewest_copies() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(2));
    let f = b.fract(x);
    let fl = b.sub(x, f);
    b.output(Loc::o(0), fl);
    listing(&compile(&b), "vfrc.skipinv r0, pa0, pa0\nvadd.skipinv o0, -r0, pa0\n");
}

/// A select: a test of a − b into p0, else, then where p0 holds (the old value kept: else's
/// registers are the result's, here the output's). `vadd`'s test takes −b in a register (pa1
/// is odd: copied), a constant negated in its bits.
#[test]
fn select() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let y = b.primary(1, Ty::Float(1));
    let c = b.primary(2, Ty::Float(2));
    let k = b.float(&[0.5, 3.0]);
    let v = b.select(Cond::Lt, x, y, c, k);
    b.output(Loc::o(0), v);
    listing(
        &compile(&b),
        "xor.skipinv r0, pa1, #0x80000000
vadd.skipinv.tlt _, p0, pa0, r0.xxxx
mov.skipinv o0, c12
limm.skipinv o1, #0x40400000
p0 mov.skipinv o0, pa2
p0 mov.skipinv o1, pa3
",
    );
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let h = b.float(&[0.5]);
    let s = b.less(x, h);
    b.output(Loc::o(0), s);
    listing(
        &compile(&b),
        "vadd.skipinv.tlt _, p0, pa0, -c12.xxxx
mov.skipinv o0, c0
p0 mov.skipinv o0, c2
",
    );
    // Constants on both sides: folded.
    let mut b = Builder::new();
    let (one, two) = (b.float(&[1.0]), b.float(&[2.0]));
    let s = b.select(Cond::Ge, one, two, one, two);
    b.output(Loc::o(0), s);
    listing(
        &compile(&b),
        "limm.skipinv o0, #0x40000000
",
    );
}

/// A block: the test, the else value, a branch over the block where the test fails (`!p0`),
/// the block, its value; the branch goes past it. Its two single floats share a pair (r0's
/// second register written by lane y, read as `.yyyy`).
#[test]
fn if_block() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let y = b.primary(1, Ty::Float(1));
    let zero = b.float(&[0.0]);
    b.begin_if(Cond::Gt, x, zero);
    let r = b.rcp(x);
    let l = b.log2(x);
    let v = b.add(r, l);
    let v = b.end_if(v, y);
    b.output(Loc::o(0), v);
    listing(
        &compile(&b),
        "vadd.skipinv.tgt _, p0, pa0, c0.xxxx
mov.skipinv o0, pa1
!p0 br #5
vrcp.skipinv r0, pa0
vlog.skipinv r0.y, pa0
vadd.skipinv r0.x, r0.xxxx, r0.yyyy
mov.skipinv o0, r0
",
    );
    // A value of the block outside it.
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    b.begin_if(Cond::Gt, x, x);
    let r = b.rcp(x);
    let v = b.end_if(r, x);
    let w = b.add(v, r);
    b.output(Loc::o(0), w);
    assert_eq!(b.compile().err(), Some(Error::Block));
}

/// An else block with a block in it: the test's branch goes to the else block, the then
/// block's end branches over it; the inner block's branch to its own end.
#[test]
fn else_and_nested() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let y = b.primary(1, Ty::Float(1));
    let zero = b.float(&[0.0]);
    b.begin_if(Cond::Gt, x, zero);
    let r = b.rcp(x);
    b.begin_else();
    b.begin_if(Cond::Gt, y, zero);
    let l = b.log2(y);
    let inner = b.end_if(l, y);
    let v = b.end_if(r, inner);
    b.output(Loc::o(0), v);
    listing(
        &compile(&b),
        "vadd.skipinv.tgt _, p0, pa0, c0.xxxx
!p0 br #4
vrcp.skipinv r0, pa0
mov.skipinv o0, r0
br #9
mov.skipinv r0, pa1
vadd.skipinv.tgt _, p0, r0, c0.xxxx
mov.skipinv r0, pa1
!p0 br #4
mov.skipinv r1, pa1
vlog.skipinv r0.y, r0.y
mov.skipinv r0, r1
mov.skipinv o0, r0
",
    );
    // The then block's value in the else block: refused.
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    b.begin_if(Cond::Gt, x, x);
    let r = b.rcp(x);
    b.begin_else();
    let s = b.add(r, x);
    let v = b.end_if(r, s);
    b.output(Loc::o(0), v);
    assert_eq!(b.compile().err(), Some(Error::Block));
}

/// Folding as the GPU rounds: a product's tie is not folded (vmul rounds it up), `mad` is
/// (product, then sum).
#[test]
fn folding() {
    let mut b = Builder::new();
    let t = b.float(&[1.0 + 1.0 / 4096.0]);
    let p = b.mul(t, t);
    b.output(Loc::o(0), p);
    let three = b.float(&[3.0]);
    let half = b.float(&[0.5]);
    let m = b.mad(three, half, three);
    b.output(Loc::o(1), m);
    listing(
        &compile(&b),
        "limm.skipinv r0, #0x3f800800\nvmul.skipinv o0.x, r0.xxxx, r0.xxxx\nlimm.skipinv o1, #0x40900000\n",
    );
}

/// A `while` loop: the test before it (a branch past it where it fails), the carried values'
/// registers, the body, the test again and the branch back. Carried values that trade places
/// (x, y = y, x): one copied aside, the rest in order.
#[test]
fn while_loop() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let y = b.primary(1, Ty::Float(1));
    let n = b.primary(2, Ty::Float(1));
    let one = b.float(&[1.0]);
    let mut t = [x; 3];
    b.begin_while(Cond::Gt, n, one, &[x, y, n], &mut t);
    let m = b.sub(t[2], one);
    let mut a = [x; 3];
    b.end_loop(Cond::Gt, m, one, &[t[1], t[0], m], &mut a);
    let o = b.sub(a[0], a[1]);
    b.output(Loc::o(0), o);
    listing(
        &compile(&b),
        "vadd.skipinv.tgt _, p0, pa2, -c2.xxxx
mov.skipinv r0, pa0
mov.skipinv r1, pa1
mov.skipinv r2, pa2
!p0 br #7
vadd.skipinv r2.x, -c1.yyyy, r2.xxxx
vadd.skipinv.tgt _, p0, r2, -c2.xxxx
mov.skipinv r3, r0
mov.skipinv r0, r1
mov.skipinv r1, r3
p0 br #-5
vadd.skipinv o0.x, -r0.yyyy, r0.xxxx
",
    );
}

/// A loop that runs at least once: the next turn's values computed in the carried registers
/// (here the output's), the end's constant loaded before the loop.
#[test]
fn loop_in_place() {
    let mut b = Builder::new();
    let c = b.primary(0, Ty::Float(4));
    let k = b.int(0);
    let i = b.float(&[0.0]);
    let mut t = [c; 3];
    b.begin_loop(&[c, k, i], &mut t);
    let h = b.float(&[0.5]);
    let v = b.mul(t[0], h);
    let one = b.int(1);
    let k2 = b.add16(t[1], one);
    let onef = b.float(&[1.0]);
    let i2 = b.add(t[2], onef);
    let hundred = b.float(&[100.0]);
    let mut a = [c; 3];
    b.end_loop(Cond::Lt, i2, hundred, &[v, k2, i2], &mut a);
    b.output(Loc::o(0), a[0]);
    b.output(Loc::o(4), a[1]);
    listing(
        &compile(&b),
        "limm.skipinv r0, #0xc2c80000
mov.skipinv o0, pa0
mov.skipinv o1, pa1
mov.skipinv o2, pa2
mov.skipinv o3, pa3
limm.skipinv r1, #0
mov.skipinv r2, c0
vmul.skipinv o0, o0, c12.xxxx
vmul.skipinv o2, o2, c12.xxxx
iaddu16.skipinv r1, r1, #1
vadd.skipinv r2.x, r2.xxxx, c1.yyyy
vadd.skipinv.tlt _, p0, r2, r0.xxxx
p0 br #-5
mov.skipinv o4, r1
",
    );
}

/// A loop's mistakes: its values outside it, an end without a start, types that differ.
#[test]
fn loop_errors() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let mut t = [x];
    b.begin_loop(&[x], &mut t);
    let y = b.add(t[0], x);
    let mut a = [x];
    b.end_loop(Cond::Lt, y, x, &[y], &mut a);
    let z = b.add(y, a[0]);
    b.output(Loc::o(0), z);
    assert_eq!(b.compile().err(), Some(Error::Block));

    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let mut a = [x];
    b.end_loop(Cond::Lt, x, x, &[x], &mut a);
    assert_eq!(b.error(), Some(Error::Block));

    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let k = b.int(1);
    let mut t = [x];
    b.begin_loop(&[x], &mut t);
    let mut a = [x];
    b.end_loop(Cond::Lt, t[0], x, &[k], &mut a);
    assert_eq!(b.error(), Some(Error::Type));
    // An `end_if` for a loop.
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let mut t = [x];
    b.begin_loop(&[x], &mut t);
    b.end_if(x, x);
    assert_eq!(b.error(), Some(Error::Block));
}
