//! The text front end: programs as text compile to the same code as built in Rust.

use exynos_5410_usc::{Builder, Cond, Error, Loc, Ty, parse};

fn same(text: &str, b: &Builder) {
    let t = parse(text).unwrap_or_else(|e| panic!("{e}")).compile().unwrap();
    let r = b.compile().unwrap();
    assert_eq!(t.to_string(), r.to_string());
    assert_eq!(t.words(), r.words());
}

#[test]
fn colour_affine() {
    let mut b = Builder::new();
    let colour = b.primary(0, Ty::Float(4));
    let scale = b.secondary(0, Ty::Float(4));
    let bias = b.secondary(4, Ty::Float(4));
    let c = b.mad(colour, scale, bias);
    let p = b.pack_unorm8(c);
    b.output(Loc::pa(0), p);
    same(
        "
        // The colour transform.
        let colour = pa0: vec4;
        let c = mad(colour, sa0: vec4, sa4: vec4);
        pa0 = pack(c);
        ",
        &b,
    );
}

#[test]
fn operators_and_swizzles() {
    let mut b = Builder::new();
    let v = b.primary(0, Ty::Float(4));
    let x = b.swizzle(v, "x");
    let zw = b.swizzle(v, "zw");
    let h = b.float(&[0.5]);
    let m = b.mul(zw, h);
    let s = b.add(m, x);
    let n = b.neg(s);
    let r = b.rcp(x);
    let d = b.mul(n, r);
    let k = b.float(&[1.0, 2.0]);
    let o = b.sub(d, k);
    b.output(Loc::o(0), o);
    same(
        "let v = pa0: vec4;
         o0 = -(v.zw * 0.5 + v.x) / v.r - vec(1.0, 2e0);",
        &b,
    );
}

#[test]
fn integers() {
    let mut b = Builder::new();
    let c = b.primary(0, Ty::Int);
    let s = b.int(8);
    let sh = b.shl(c, s);
    let m = b.int(0xff00);
    let a = b.and(sh, m);
    let n = b.not(a);
    let r = b.or(n, c);
    b.output(Loc::pa(0), r);
    same("let c = pa0: int; pa0 = ~(c << 8 & 0xff00) | c;", &b);
}

#[test]
fn select_and_block() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let y = b.primary(1, Ty::Float(1));
    let zero = b.float(&[0.0]);
    let s = b.select(Cond::Le, x, y, x, y);
    let h = b.float(&[0.5]);
    b.begin_if(Cond::Gt, x, zero);
    let r = b.rcp(x);
    let l = b.log2(x);
    let v = b.add(r, l);
    let v = b.end_if(v, h);
    let o = b.add(v, s);
    b.output(Loc::o(0), o);
    same(
        "let x = pa0: float;
         let y = pa1: float;
         let s = select(x <= y, x, y);
         let v = if x > 0.0 {
             let r = rcp(x);   // only where x > 0
             r + log2(x)
         } else 0.5;
         o0 = v + s;",
        &b,
    );
}

#[test]
fn errors() {
    assert_eq!(parse("let x = pa0: float;\no0 = x +;").err(), Some(Error::Syntax(28)));
    assert_eq!(parse("o0 = y;").err(), Some(Error::Syntax(5)));
    assert_eq!(parse("let x = pa0: vec2; o0 = x.q;").err(), Some(Error::Swizzle));
    // A block's name is gone after it.
    assert_eq!(
        parse("let x = pa0: float; let v = if x > 0.0 { let r = rcp(x); r } else x; o0 = r;").err(),
        Some(Error::Syntax(74))
    );
}

#[test]
fn else_blocks_and_loops() {
    let mut b = Builder::new();
    let x = b.primary(0, Ty::Float(1));
    let y = b.primary(1, Ty::Float(1));
    let zero = b.float(&[0.0]);
    let one = b.float(&[1.0]);
    // s = sum over i of x × i, unrolled.
    let mut s = zero;
    for i in 0..3 {
        let k = b.float(&[i as f32]);
        let t = b.mul(x, k);
        s = b.add(s, t);
    }
    b.begin_if(Cond::Gt, x, zero);
    let r = b.rcp(x);
    b.begin_else();
    b.begin_if(Cond::Lt, y, one);
    let l = b.log2(y);
    let inner = b.end_if(l, one);
    let v = b.end_if(r, inner);
    let o = b.add(v, s);
    b.output(Loc::o(0), o);
    same(
        "let x = pa0: float;
         let y = pa1: float;
         let s = 0.0;
         for i in 0..3 {
             let t = x * i;      // gone after each turn
             s = s + t;
         }
         let v = if x > 0.0 {
             rcp(x)
         } else if y < 1.0 {
             log2(y)
         } else 1.0;
         o0 = v + s;",
        &b,
    );
    // An outer name assigned in an `if` block.
    assert_eq!(
        parse("let x = pa0: float; let v = if x > 0.0 { x = 1.0; x } else x; o0 = v;").err(),
        Some(Error::Syntax(41))
    );
}
