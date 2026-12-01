//! The programs `exynos_5410_usc` compiles for the test, run by `build.rs` on the host: the
//! source of `$OUT_DIR/compiled.rs`, which `probes.rs` includes.
//!
//! - `COMPILED`: probes (as `probes::Probe`), each a program of constants whose result is
//!   written to pa0, with the word expected, worked out here in `f32`. Their constants come
//!   through pa0 (0.0), so that the compiler cannot fold them. Their values are such
//!   that the GPU's result is exact (sums and products of short binary fractions; reciprocals
//!   and square roots only through a pack to bytes, which absorbs an ulp or two).
//! - `COLOUR_CORE`, `MODULATE_CORE` (and their temporaries): the colour transform's and the
//!   modulated texture's pixel programs, which replace `sgx_render`'s hand-written ones.
//! - `CUBE_VERTEX_CORE`, `LIT_VERTEX_CORE`: the perspective cube's vertex programs (`cube.rs`).
//! - `BLEND_PIXEL_CORE`: the blending layers' pixel program (`blend.rs`).
//! - `TEX_VERTEX_CORE`, `TEX_PIXEL_CORE`: the texture tests' programs (`texture.rs`).

use std::fmt::Write;

use exynos_5410_usc::{Builder, Cond, Loc, Program, Ty, Value};

/// The temporaries and instructions a probe may have (`sgx_render`'s `PROBE_TEMPS`,
/// `PROBE_INSTRUCTIONS`).
const PROBE_TEMPS: u32 = 8;
const PROBE_INSTRUCTIONS: usize = 24;

fn compile(name: &str, b: &Builder) -> Program {
    b.compile().unwrap_or_else(|e| panic!("{name}: {e}"))
}

/// 0.0..1.0 to a byte as `vpcku8f32.scale` does it (measured: rounded to the nearest, ties to
/// even, clamped).
fn byte(x: f32) -> u32 {
    (x.clamp(0.0, 1.0) * 255.0).round_ties_even() as u32
}

fn bytes(v: [f32; 4]) -> u32 {
    byte(v[0]) | byte(v[1]) << 8 | byte(v[2]) << 16 | byte(v[3]) << 24
}

struct Probe {
    name: &'static str,
    /// Builds the program, its result to pa0; gives the word expected.
    build: fn(&mut Builder) -> u32,
}

/// The constants `v`, as an input the compiler cannot fold: 0.0 + v, the 0.0 read from pa0 (a
/// probe's flat colour, 0). (The compiler folds arithmetic on constants, which would leave
/// the GPU nothing to do.)
fn f(b: &mut Builder, v: &[f32]) -> Value {
    let zero = b.primary(0, Ty::Float(1));
    let c = b.float(v);
    b.add(zero, c)
}

/// The result to pa0.
fn out(b: &mut Builder, v: Value) {
    b.output(Loc::pa(0), v);
}

/// `cond` on a − b for a − b = −1, 0 and 1 (a 1.5, 2.5, 3.5; b 2.5): 1.0, 2.0 and 4.0 where it
/// holds, summed.
fn conditions(b: &mut Builder, cond: Cond) -> u32 {
    let y = f(b, &[2.5]);
    let zero = b.float(&[0.0]);
    let mut sum = zero;
    let mut expected = 0.0f32;
    for (k, x) in [1.5f32, 2.5, 3.5].into_iter().enumerate() {
        let xv = f(b, &[x]);
        let w = (1 << k) as f32;
        let wv = f(b, &[w]);
        let v = b.select(cond, xv, y, wv, zero);
        sum = b.add(sum, v);
        let d = x - 2.5;
        let holds = match cond {
            Cond::Gt => d > 0.0,
            Cond::Ge => d >= 0.0,
            Cond::Eq => d == 0.0,
            Cond::Lt => d < 0.0,
            Cond::Le => d <= 0.0,
            Cond::Ne => d != 0.0,
        };
        if holds {
            expected += w;
        }
    }
    out(b, sum);
    expected.to_bits()
}

const PROBES: &[Probe] = &[
    Probe {
        name: "usc: mad of a pair by a single float (broadcast)",
        build: |b| {
            let (a, s, c) = (f(b, &[1.5, 2.0]), f(b, &[3.0]), f(b, &[0.25, 0.5]));
            let m = b.mad(a, s, c);
            let y = b.comp(m, 1);
            out(b, y);
            (2.0f32 * 3.0 + 0.5).to_bits()
        },
    },
    Probe {
        name: "usc: sub (vadd's sources swapped, the first negated)",
        build: |b| {
            let (a, c) = (f(b, &[5.0, 7.0]), f(b, &[1.5, 2.25]));
            let d = b.sub(a, c);
            let y = b.comp(d, 1);
            out(b, y);
            (7.0f32 - 2.25).to_bits()
        },
    },
    Probe {
        name: "usc: dot of four",
        build: |b| {
            let (a, c) = (f(b, &[1.0, 2.0, 3.0, 4.0]), f(b, &[0.5, 0.25, 2.0, 1.0]));
            let d = b.dot(a, c);
            out(b, d);
            11.0f32.to_bits()
        },
    },
    Probe {
        name: "usc: a destination on its source's registers, lanes crossed (x)",
        build: |b| {
            let (a, c) = (f(b, &[2.0, 3.0]), f(b, &[5.0, 7.0]));
            let yx = b.swizzle(a, "yx");
            let m = b.mul(yx, c);
            let x = b.comp(m, 0);
            out(b, x);
            15.0f32.to_bits()
        },
    },
    Probe {
        name: "usc: a destination on its source's registers, lanes crossed (y)",
        build: |b| {
            let (a, c) = (f(b, &[2.0, 3.0]), f(b, &[5.0, 7.0]));
            let yx = b.swizzle(a, "yx");
            let m = b.mul(yx, c);
            let y = b.comp(m, 1);
            out(b, y);
            14.0f32.to_bits()
        },
    },
    Probe {
        name: "usc: x and z read in place (a vector source four registers wide)",
        build: |b| {
            let (a, c) = (f(b, &[2.0, 3.0, 5.0, 7.0]), f(b, &[11.0, 13.0]));
            let xz = b.swizzle(a, "xz");
            let wy = b.swizzle(a, "wy");
            let m = b.mad(xz, c, wy);
            let y = b.comp(m, 1);
            out(b, y);
            (5.0f32 * 13.0 + 3.0).to_bits()
        },
    },
    Probe {
        name: "usc: pack of four (0.5 a tie, to even)",
        build: |b| {
            let v = f(b, &[0.0, 0.5, 1.0, 0.25]);
            let p = b.pack_unorm8(v);
            out(b, p);
            bytes([0.0, 0.5, 1.0, 0.25])
        },
    },
    Probe {
        name: "usc: unpack, scale, pack",
        build: |b| {
            let t = b.int(0x0080_ff40);
            let u = b.unpack_unorm8(t);
            let q = f(b, &[0.25]);
            let m = b.mul(u, q);
            let p = b.pack_unorm8(m);
            out(b, p);
            let c = [0x40, 0xff, 0x80, 0].map(|x| x as f32 / 255.0 * 0.25);
            bytes(c)
        },
    },
    Probe {
        name: "usc: normalize (3, 4), packed",
        build: |b| {
            let v = f(b, &[3.0, 4.0]);
            let n = b.normalize(v);
            let one = f(b, &[1.0, 0.0]);
            let c = b.vec(&[n, one]);
            let p = b.pack_unorm8(c);
            out(b, p);
            bytes([0.6, 0.8, 1.0, 0.0])
        },
    },
    Probe {
        name: "usc: rcp, rsq, log2, exp2, packed",
        build: |b| {
            let v = f(b, &[4.0, 16.0, 0.5, -2.0]);
            let (x, y, z, w) = (b.comp(v, 0), b.comp(v, 1), b.comp(v, 2), b.comp(v, 3));
            let r = b.rcp(x);
            let s = b.rsq(y);
            let l = b.log2(z);
            let l = b.neg(l);
            let e = b.exp2(w);
            let c = b.vec(&[r, s, l, e]);
            let p = b.pack_unorm8(c);
            out(b, p);
            bytes([0.25, 0.25, 1.0, 0.25])
        },
    },
    Probe {
        name: "usc: fract and floor",
        build: |b| {
            let v = f(b, &[-1.25, 2.75]);
            let fr = b.fract(v);
            let fl = b.floor(v);
            let s = b.add(fr, fl);
            let x = b.comp(fr, 0);
            let y = b.comp(fl, 1);
            let sy = b.comp(s, 1);
            let a = b.mul(x, y);
            let a = b.add(a, sy);
            out(b, a);
            (0.75f32 * 2.0 + 2.75).to_bits()
        },
    },
    Probe {
        name: "usc: clamp, min, max, abs",
        build: |b| {
            let v = f(b, &[1.75, -0.5, 0.25]);
            let (lo, hi) = (f(b, &[0.0]), f(b, &[1.0]));
            let c = b.clamp(v, lo, hi);
            let w = f(b, &[-3.0]);
            let a = b.abs(w);
            let s = b.sum(c);
            let r = b.mad(s, a, s);
            out(b, r);
            ((1.0f32 + 0.0 + 0.25) * 4.0).to_bits()
        },
    },
    Probe {
        name: "usc: mix, packed",
        build: |b| {
            let (x, y) = (f(b, &[0.0, 1.0]), f(b, &[1.0, 0.5]));
            let t = f(b, &[0.25]);
            let m = b.mix(x, y, t);
            let rest = f(b, &[0.5, 0.375]);
            let c = b.vec(&[m, rest]);
            let p = b.pack_unorm8(c);
            out(b, p);
            bytes([0.25, 0.875, 0.5, 0.375])
        },
    },
    Probe {
        name: "usc: integers: shl, and, not, add16, mul16",
        build: |b| {
            let a = b.int(0x0012_0034);
            let eight = b.int(8);
            let s = b.shl(a, eight);
            let m = b.int(0x00ff_ff00);
            let x = b.and(s, m);
            let n = b.not(x);
            let k = b.int(0x0003_0002);
            let p = b.mul16(n, k);
            let q = b.add16(p, a);
            out(b, q);
            let n = !((0x0012_0034u32 << 8) & 0x00ff_ff00);
            let lane = |w: u32, s: u32| (w >> s & 0xffff) as u16;
            let mul = |s| lane(n, s).wrapping_mul(lane(0x0003_0002, s)).wrapping_add(lane(0x0012_0034, s)) as u32;
            mul(0) | mul(16) << 16
        },
    },
    Probe {
        name: "usc: eight floats live at once (registers reused)",
        build: |b| {
            let a = f(b, &[1.0, 2.0, 3.0, 4.0]);
            let c = f(b, &[0.5, 0.5, 0.5, 0.5]);
            let d = b.mul(a, c);
            let e = b.add(d, a);
            let g = b.mul(e, d);
            let h = b.swizzle(g, "wzyx");
            let k = b.add(h, e);
            let s = b.sum(k);
            out(b, s);
            let (a, d) = ([1.0f32, 2.0, 3.0, 4.0], [0.5f32, 1.0, 1.5, 2.0]);
            let e: Vec<f32> = (0..4).map(|i| d[i] + a[i]).collect();
            let g: Vec<f32> = (0..4).map(|i| e[i] * d[i]).collect();
            ((0..4).map(|i| g[3 - i] + e[i]).sum::<f32>()).to_bits()
        },
    },
    Probe {
        name: "usc: select, a gt b (a − b = −1, 0, 1: 1, 2, 4 where it holds)",
        build: |b| conditions(b, Cond::Gt),
    },
    Probe {
        name: "usc: select, a ge b (a − b = −1, 0, 1: 1, 2, 4 where it holds)",
        build: |b| conditions(b, Cond::Ge),
    },
    Probe {
        name: "usc: select, a eq b (a − b = −1, 0, 1: 1, 2, 4 where it holds)",
        build: |b| conditions(b, Cond::Eq),
    },
    Probe {
        name: "usc: select, a lt b (a − b = −1, 0, 1: 1, 2, 4 where it holds)",
        build: |b| conditions(b, Cond::Lt),
    },
    Probe {
        name: "usc: select, a le b (a − b = −1, 0, 1: 1, 2, 4 where it holds)",
        build: |b| conditions(b, Cond::Le),
    },
    Probe {
        name: "usc: select, a ne b (a − b = −1, 0, 1: 1, 2, 4 where it holds)",
        build: |b| conditions(b, Cond::Ne),
    },
    Probe {
        name: "usc: select of a pair (then: 2.0, 0.25), its lanes summed",
        build: |b| {
            let (x, y) = (f(b, &[0.75]), f(b, &[0.5]));
            let (t, e) = (f(b, &[2.0, 0.25]), f(b, &[8.0, 16.0]));
            let s = b.select(Cond::Gt, x, y, t, e);
            let (s0, s1) = (b.comp(s, 0), b.comp(s, 1));
            let a = b.add(s0, s1);
            out(b, a);
            (2.0f32 + 0.25).to_bits()
        },
    },
    Probe {
        name: "usc: two blocks, one run (9 + 3), one skipped (0.5); 5.0 loaded in the skipped one, used after",
        build: |b| {
            let (x, y) = (f(b, &[3.0]), f(b, &[2.0]));
            let (e1, e2) = (b.float(&[0.25]), b.float(&[0.5]));
            b.begin_if(Cond::Gt, x, y);
            let m = b.mad(x, x, x);
            let v1 = b.end_if(m, e1);
            b.begin_if(Cond::Gt, y, x);
            let five = b.float(&[5.0]);
            let m = b.mul(y, five);
            let v2 = b.end_if(m, e2);
            let s = b.add(v1, v2);
            let five = b.float(&[5.0]);
            let s = b.add(s, five);
            out(b, s);
            (12.0f32 + 0.5 + 5.0).to_bits()
        },
    },
    Probe {
        name: "usc: select on a − 0 (c0 in the test): −0.5 > 0 no (8.0), 0.25 > 0 yes (1.0)",
        build: |b| {
            let (x, y) = (f(b, &[-0.5]), f(b, &[0.25]));
            let zero = b.float(&[0.0]);
            let (one, eight) = (f(b, &[1.0]), f(b, &[8.0]));
            let s = b.select(Cond::Gt, x, zero, one, eight);
            let t = b.select(Cond::Gt, y, zero, one, eight);
            let t2 = b.add(t, t);
            let a = b.add(s, t2);
            out(b, a);
            (8.0f32 + 2.0).to_bits()
        },
    },
    Probe {
        name: "usc text: else if (x 3.0, y 0.5: the second, 2.0)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;           // 0.0, so that nothing folds
                 let x = z + 3.0;
                 let y = z + 0.5;
                 pa0 = if x < 0.0 { rcp(x) } else if y < 1.0 { y * 4.0 } else 8.0;",
            );
            2.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: an else block (y 0.5 > 1.0 no: x x 3.0, 9.0)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let x = z + 3.0;
                 let y = z + 0.5;
                 pa0 = if y > 1.0 { 16.0 + y } else { x * x };",
            );
            9.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a block in a block (x 3.0: a 6.0, 6.0 + 0.5)",
        build: |b| {
            *b = parse(
                "let x = pa0: float + 3.0;
                 let v = if x > 1.0 {
                     let a = x * 2.0;
                     if a > 5.0 { a + 0.5 } else a
                 } else 0.25;
                 pa0 = v;",
            );
            6.5f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a loop, unrolled (s = 2s + i four times from 1: 27)",
        build: |b| {
            *b = parse(
                "let s = pa0: float + 1.0;
                 for i in 0..4 { s = s * 2.0 + i; }
                 pa0 = s;",
            );
            27.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a loop of 100 turns, branching back (s = 1 + 0.5 × 100: 51)",
        build: |b| {
            *b = parse(
                "let s = pa0: float + 1.0;
                 for i in 0..100 { s = s + 0.5; }
                 pa0 = s;",
            );
            51.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: while x < 100, x doubled from 1 (7 turns: 7 × 1000 + 128)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let x = z + 1.0;
                 let n = z;
                 while x < 100.0 { x = x * 2.0; n = n + 1.0; }
                 pa0 = n * 1000.0 + x;",
            );
            7128.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a while loop that runs no turn (x 200: 200)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let x = z + 200.0;
                 let n = z;
                 while x < 100.0 { x = x * 2.0; n = n + 1.0; }
                 pa0 = n * 1000.0 + x;",
            );
            200.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a loop in a loop (3 × 4 turns: 12)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let s = z;
                 let i = z + 3.0;              // counted down, to 0 (c0)
                 while i > 0.0 {
                     let j = z + 4.0;
                     while j > 0.0 { s = s + 1.0; j = j - 1.0; }
                     i = i - 1.0;
                 }
                 pa0 = s;",
            );
            12.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: values carried in order (a, b = a + b, a three times from 1, 2: 74)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = z + 1.0;
                 let b = z + 2.0;
                 let n = z + 3.0;              // counted down, to 0 (c0)
                 while n > 0.0 { let t = a; a = b + a; b = t; n = n - 1.0; }
                 pa0 = a * 10.0 + b;",
            );
            74.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a loop in a loop counting up (3 × 4 turns: 12; single floats in pairs' y)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let s = z;
                 let i = z;
                 while i < 3.0 {
                     let j = z;
                     while j < 4.0 { s = s + 1.0; j = j + 1.0; }
                     i = i + 1.0;
                 }
                 pa0 = s;",
            );
            12.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: carried in order, counting up (a, b = a + b, a three times: 74; pairs' y)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = z + 1.0;
                 let b = z + 2.0;
                 let n = z;
                 while n < 3.0 { let t = a; a = b + a; b = t; n = n + 1.0; }
                 pa0 = a * 10.0 + b;",
            );
            74.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: values trading places (a, b = b, a three times from 1, 2: 21)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = z + 1.0;
                 let b = z + 2.0;
                 let n = z + 3.0;              // counted down, to 0 (c0)
                 while n > 0.0 { let t = a; a = b; b = t; n = n - 1.0; }
                 pa0 = a * 10.0 + b;",
            );
            21.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a vec2 carried (1, 2 doubled three times: 8 + 16 × 100)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let p = vec(z + 1.0, z + 2.0);
                 let n = z + 3.0;              // counted down, to 0 (c0)
                 while n > 0.0 { p = p * 2.0; n = n - 1.0; }
                 pa0 = p.x + p.y * 100.0;",
            );
            1608.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: for i in 0..n, n computed (5: 0 + 1 + 2 + 3 + 4)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let s = z;
                 for i in 0..z + 5.0 { s = s + i; }
                 pa0 = s;",
            );
            10.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a block in a loop (i from 6 down: > 3 + 1, else + 10: 33)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let s = z;
                 let i = z + 6.0;
                 while i > 0.0 {
                     s = if i > 3.0 { s + 1.0 } else (s + 10.0);
                     i = i - 1.0;
                 }
                 pa0 = s;",
            );
            33.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: dot of three (vdp3; (1, 2, 3).(16, 32, 64): 272)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.0, 2.0, 3.0) + z;
                 let b = vec(16.0, 32.0, 64.0) + z;
                 pa0 = dot(a, b);",
            );
            272.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: dot of a negated (its sign on b: -336)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.0, 2.0, 3.0, 0.5) + z;
                 let b = vec(16.0, 32.0, 64.0, 128.0) + z;
                 pa0 = dot(-a, b);",
            );
            (-336.0f32).to_bits()
        },
    },
    Probe {
        name: "usc text: dot rounded as vdp (once: 2^-11 + 2^-24; by products, 2^-11 + 2^-23)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.000244140625, 1.0, 0.0, 0.0) + z;
                 let b = vec(1.000244140625, -1.0, 0.0, 0.0) + z;
                 pa0 = dot(a, b);",
            );
            0x3a00_0400
        },
    },
    Probe {
        name: "usc text: dot in a block (1, 2, 3, 4) squared where 0.25 < 0.5: 30",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.0, 2.0, 3.0, 4.0) + z;
                 let x = z + 0.25;
                 let d = if x < 0.5 { dot(a, a) } else x;
                 pa0 = d;",
            );
            30.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: two dots (i0 written again): 11 + 2 x 5.3125",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.0, 2.0, 3.0, 4.0) + z;
                 let b = vec(0.5, 0.25, 2.0, 1.0) + z;
                 pa0 = dot(a, b) + dot(b, b) * 2.0;",
            );
            21.625f32.to_bits()
        },
    },
    Probe {
        name: "usc text: a dot by a single float after it (11 x 5: 55; pairs' y)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.0, 2.0, 3.0, 4.0) + z;
                 let b = vec(0.5, 0.25, 2.0, 1.0) + z;
                 pa0 = dot(a, b) * (z + 5.0);",
            );
            55.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: dots summed in a loop (3 turns of 30: 90)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let a = vec(1.0, 2.0, 3.0, 4.0) + z;
                 let s = z;
                 let i = z;
                 while i < 3.0 {
                     s = s + dot(a, a);
                     i = i + 1.0;
                 }
                 pa0 = s;",
            );
            90.0f32.to_bits()
        },
    },
    Probe {
        name: "usc text: normalize of three ((3, 0, 4): 0.6, 0, 0.8 packed)",
        build: |b| {
            *b = parse(
                "let z = pa0: float;
                 let n = normalize(vec(3.0, 0.0, 4.0) + z);
                 pa0 = pack(vec(n, 1.0));",
            );
            bytes([0.6, 0.0, 0.8, 1.0])
        },
    },
    Probe {
        name: "usc: less than a constant (0.375 < 0.5: 1.0, 0.75 < 0.5: 0.0), summed",
        build: |b| {
            let (x, y) = (f(b, &[0.375]), f(b, &[0.75]));
            let h = b.float(&[0.5]);
            let (l, m) = (b.less(x, h), b.less(y, h));
            let two = b.float(&[2.0]);
            let m2 = b.mul(m, two);
            let a = b.add(l, m2);
            out(b, a);
            1.0f32.to_bits()
        },
    },
];

/// The colour transform: the iterated colour (pa0..pa3) × scale (sa0..sa3) + bias
/// (sa4..sa7), packed over pa0.
/// The colour transform's program, from text.
fn colour() -> Program {
    text(
        "colour",
        "let colour = pa0: vec4;          // the iterated colour
         pa0 = pack(mad(colour, sa0: vec4, sa4: vec4));",
    )
}

/// The modulated texture: the texel at pa4, pa5 (state sa0..sa3) as floats, times the colour
/// (pa0..pa3), packed over pa0.
/// The predicate scene's program, by a block: white (0xffffffff) where red − blue meets `cond`,
/// else black (`sgx_render`'s `PREDICATE_BRANCH_CORE` after its test).
///
/// And a loop whose turns differ from pixel to pixel: n, the turns of x = 16 × red taken down
/// by 1 while above 0 (1 to 16 across the Gouraud triangle), against ceil(x) (at least 1)
/// worked out without it; the test is on red − blue + 4 (n − ceil(x)), which is red − blue
/// where the loop counted right, and 4 off (the other colour, nearly everywhere) where not.
fn branch(cond: Cond) -> Program {
    let mut b = Builder::new();
    let (r, bl) = (b.primary(0, Ty::Float(1)), b.primary(2, Ty::Float(1)));
    let (zero, one, four, sixteen) = (b.float(&[0.0]), b.float(&[1.0]), b.float(&[4.0]), b.float(&[16.0]));
    let x = b.mul(r, sixteen);
    let mut turn = [x; 2];
    b.begin_loop(&[x, zero], &mut turn);
    let x1 = b.sub(turn[0], one);
    let n1 = b.add(turn[1], one);
    let mut after = [x; 2];
    b.end_loop(Cond::Gt, x1, zero, &[x1, n1], &mut after);
    // ceil(x) = floor(x) + (1 where fract(x) > 0), at least 1.
    let f = b.fract(x);
    let fl = b.sub(x, f);
    let up = b.select(Cond::Gt, f, zero, one, zero);
    let c = b.add(fl, up);
    let c = b.max(c, one);
    let e = b.sub(after[1], c);
    let d = b.sub(r, bl);
    let t = b.mad(e, four, d);
    let black = b.int(0);
    b.begin_if(cond, t, zero);
    let white = b.int(0xffff_ffff);
    let v = b.end_if(white, black);
    b.output(Loc::pa(0), v);
    compile("branch", &b)
}

/// The modulated texture's program, from text.
fn modulate() -> Program {
    text(
        "modulate",
        "let texel = unpack(sample(pa4: vec2, 0));
         pa0 = pack(texel * pa0: vec4);",
    )
}

/// The perspective cube's vertex program (`cube.rs`): the position (pa0..pa2) through a 4 × 4
/// matrix, its columns in sa0..sa15, to clip space in o0..o3; the packed colour (pa3) to four
/// floats in o4..o7.
fn cube_vertex() -> Program {
    text(
        "cube vertex",
        "let v = pa0: vec3;
         o0 = sa12: vec4 + sa0: vec4 * v.x + sa4: vec4 * v.y + sa8: vec4 * v.z;
         o4 = unpack(pa3: int);",
    )
}

/// The lit cube's vertex program (`cube.rs`, its layout `LIT_ELEMENTS`): the position (pa4..pa6)
/// through the matrix (sa0..sa15) to o0..o3; the normal (pa0..pa2) turned by the rotation's
/// columns (sa16, sa20, sa24), its dot product with the light (sa28) at least 0, plus the
/// ambient light (sa32), times the colour (pa3) unpacked, to o4..o7.
fn lit_vertex() -> Program {
    text(
        "lit vertex",
        "let p = pa4: vec3;
         o0 = sa12: vec4 + sa0: vec4 * p.x + sa4: vec4 * p.y + sa8: vec4 * p.z;
         let n = pa0: vec3;
         let m = sa16: vec3 * n.x + sa20: vec3 * n.y + sa24: vec3 * n.z;
         let d = max(dot(m, sa28: vec3), 0.0) + sa32: float;
         o4 = unpack(pa3: int) * d;",
    )
}

/// The textured cube's vertex program (`cube.rs`, its layout `VARYING_ELEMENTS`: the position
/// and colour in pa0..pa3, the normal in pa4..pa6, u, v in pa8, pa9), as the lit cube's, with
/// three varyings: 0 the lit colour (3 floats, o4..o6), 1 the texture coordinates (o7, o8), 2
/// the normal as a colour, n / 2 + 1/2, and 1.0 (o9..o12).
fn varying_vertex() -> Program {
    text(
        "varying vertex",
        "let p = pa0: vec3;
         o0 = sa12: vec4 + sa0: vec4 * p.x + sa4: vec4 * p.y + sa8: vec4 * p.z;
         let n = pa4: vec3;
         let m = sa16: vec3 * n.x + sa20: vec3 * n.y + sa24: vec3 * n.z;
         let d = max(dot(m, sa28: vec3), 0.0) + sa32: float;
         let lit = unpack(pa3: int) * d;
         o4 = lit.x; o5 = lit.y; o6 = lit.z;
         o7 = pa8: float; o8 = pa9: float;
         let t = n * 0.5 + 0.5;
         o9 = t.x; o10 = t.y; o11 = t.z; o12 = 1.0;",
    )
}

/// The textured cube's pixel program: the varyings iterated one after another (the lit colour
/// pa0..pa2, pa3 its 1.0: a varying of 3 floats takes 4 registers; the coordinates pa4, pa5;
/// the normal's colour pa6..pa9), the texel (the TAG state at sa0) times the lit colour, plus
/// the normal's colour times the uniform at sa4..sa6; the fourth varying's last float as
/// alpha.
fn varying_pixel() -> Program {
    text(
        "varying pixel",
        "let texel = unpack(sample(pa4: vec2, 0));
         let c = texel.xyz * pa0: vec3 + pa6: vec3 * sa4: vec3;
         pa0 = pack(vec(c.x, c.y, c.z, pa9: float));",
    )
}

/// The blending layers' pixel program (`blend.rs`): their colour, a varying of 4 floats
/// (pa0..pa3), packed over pa0; `sgx_render` blends it into the tile.
fn blend_pixel() -> Program {
    text("blend pixel", "pa0 = pack(pa0: vec4);")
}

/// The texture tests' vertex program (`texture.rs`): the position as it is (pa0..pa2, w 1)
/// to o0..o3, the texture coordinates (pa4, pa5) to o4, o5, a varying of 2 floats.
fn tex_vertex() -> Program {
    text(
        "tex vertex",
        "o0 = pa0: float; o1 = pa1: float; o2 = pa2: float; o3 = 1.0;
         o4 = pa4: float; o5 = pa5: float;",
    )
}

/// The texture tests' pixel program: the texture (the TAG state at sa0) sampled at the
/// coordinates (pa0, pa1), its word as it comes back to pa0.
fn tex_pixel() -> Program {
    text("tex pixel", "pa0 = sample(pa0: vec2, 0);")
}

/// The program `src` (the text front end's) compiles to.
fn text(name: &str, src: &str) -> Program {
    compile(name, &parse(src))
}

/// The builder of `src`.
fn parse(src: &str) -> Builder {
    exynos_5410_usc::parse(src).unwrap_or_else(|e| panic!("{e}: {src}"))
}

fn words(s: &mut String, name: &str, p: &Program) {
    writeln!(s, "/// Compiled:\n///\n{}", p.to_string().lines().map(|l| format!("///     {l}\n")).collect::<String>())
        .unwrap();
    writeln!(s, "pub const {name}_CORE: [u32; {}] = {:#010x?};", p.words().len(), p.words()).unwrap();
    writeln!(s, "pub const {name}_TEMPS: u32 = {};\n", p.temps()).unwrap();
}

/// `compiled.rs`.
pub fn source() -> String {
    let mut s = String::from("// Written by build.rs (compiled.rs) from exynos_5410_usc's output.\n\n");
    writeln!(s, "/// The probes `build.rs` compiled.\npub const COMPILED: [Probe; {}] = [", PROBES.len()).unwrap();
    for p in PROBES {
        let mut b = Builder::new();
        let expected = (p.build)(&mut b);
        let program = compile(p.name, &b);
        assert!(program.temps() <= PROBE_TEMPS, "{}: {} temporaries\n{program}", p.name, program.temps());
        assert!(program.insts().len() <= PROBE_INSTRUCTIONS, "{}: too long\n{program}", p.name);
        writeln!(
            s,
            "    Probe {{ name: {:?}, code: {:?}, expected: {:#010x} }},",
            p.name,
            program.to_string(),
            expected
        )
        .unwrap();
    }
    s.push_str("];\n\n");
    words(&mut s, "COLOUR", &colour());
    // The predicate scenes' branch programs: white where red − blue meets the condition.
    writeln!(s, "/// The predicate scenes' branch programs, compiled, in `Cond::ALL`'s order.").unwrap();
    writeln!(s, "pub const BRANCH_CORES: [(&[u32], u32); {}] = [", Cond::ALL.len()).unwrap();
    for cond in Cond::ALL {
        let p = branch(cond);
        writeln!(
            s,
            "    // {cond:?}:
{}    (&{:#010x?}, {}),",
            p.to_string()
                .lines()
                .map(|l| format!(
                    "    //     {l}
"
                ))
                .collect::<String>(),
            p.words(),
            p.temps()
        )
        .unwrap();
    }
    s.push_str(
        "];

",
    );
    words(&mut s, "MODULATE", &modulate());
    words(&mut s, "CUBE_VERTEX", &cube_vertex());
    words(&mut s, "LIT_VERTEX", &lit_vertex());
    words(&mut s, "VARYING_VERTEX", &varying_vertex());
    words(&mut s, "VARYING_PIXEL", &varying_pixel());
    words(&mut s, "BLEND_PIXEL", &blend_pixel());
    words(&mut s, "TEX_VERTEX", &tex_vertex());
    words(&mut s, "TEX_PIXEL", &tex_pixel());
    s
}
