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

/// `while` and long `for` loops: the names assigned carried round, the rest read as they are.
#[test]
fn branching_loops() {
    // while x < 100 { x = x * 2; n = n + 1 }
    let mut b = Builder::new();
    let z = b.primary(0, Ty::Float(1));
    let one = b.float(&[1.0]);
    let x = b.add(z, one);
    let hundred = b.float(&[100.0]);
    let two = b.float(&[2.0]);
    let mut t = [z; 2];
    b.begin_while(Cond::Lt, x, hundred, &[x, z], &mut t);
    let x2 = b.mul(t[0], two);
    let n2 = b.add(t[1], one);
    let mut a = [z; 2];
    b.end_loop(Cond::Lt, x2, hundred, &[x2, n2], &mut a);
    let o = b.add(a[1], a[0]);
    b.output(Loc::pa(0), o);
    same(
        "let z = pa0: float;
         let x = z + 1.0;
         let n = z;
         let two = 2.0;             // read in it, not carried
         while x < 100.0 {
             x = x * two;
             n = n + 1.0;
         }
         pa0 = n + x;",
        &b,
    );
    // for i in 0..100 (more than are unrolled): no test before it.
    let mut b = Builder::new();
    let s = b.primary(0, Ty::Float(1));
    let bound = b.float(&[100.0]);
    let zero = b.float(&[0.0]);
    let mut t = [s; 2];
    b.begin_loop(&[zero, s], &mut t);
    let s2 = b.add(t[1], t[0]);
    let one = b.float(&[1.0]);
    let i2 = b.add(t[0], one);
    let mut a = [s; 2];
    b.end_loop(Cond::Lt, i2, bound, &[i2, s2], &mut a);
    b.output(Loc::pa(0), a[1]);
    same("let s = pa0: float; for i in 0..100 { s = s + i; } pa0 = s;", &b);
    // A bound computed: tested before the first turn too.
    let mut b = Builder::new();
    let s = b.primary(0, Ty::Float(1));
    let n = b.primary(1, Ty::Float(1));
    let zero = b.float(&[0.0]);
    let mut t = [s; 2];
    b.begin_while(Cond::Lt, zero, n, &[zero, s], &mut t);
    let s2 = b.add(t[1], t[0]);
    let one = b.float(&[1.0]);
    let i2 = b.add(t[0], one);
    let mut a = [s; 2];
    b.end_loop(Cond::Lt, i2, n, &[i2, s2], &mut a);
    b.output(Loc::pa(0), a[1]);
    same("let s = pa0: float; let n = pa1: float; for i in 0..n { s = s + i; } pa0 = s;", &b);
}

/// A name assigned another's value from the turn's start (`t = s` before `s` changes) is
/// carried too, which only building the body carrying `s` shows; too many carried names.
#[test]
fn carried_names() {
    let mut b = Builder::new();
    let z = b.primary(0, Ty::Float(1));
    let one = b.float(&[1.0]);
    let s = b.add(z, one);
    let four = b.float(&[4.0]);
    let mut t = [z; 2];
    b.begin_while(Cond::Lt, s, four, &[z, s], &mut t);
    let s2 = b.add(t[1], one);
    let mut a = [z; 2];
    b.end_loop(Cond::Lt, s2, four, &[t[1], s2], &mut a);
    b.output(Loc::pa(0), a[0]);
    same(
        "let z = pa0: float;
         let t = z;
         let s = z + 1.0;
         while s < 4.0 { t = s; s = s + 1.0; }
         pa0 = t;",
        &b,
    );
    let mut src = String::from("let z = pa0: float;");
    for k in 0..9 {
        src += &format!("let a{k} = z;");
    }
    src += "while z < 1.0 {";
    for k in 0..9 {
        src += &format!("a{k} = a{k} + 1.0;");
    }
    src += "} pa0 = a0;";
    assert_eq!(parse(&src).err(), Some(Error::Full));
}

/// Constants a loop's body loads (in a block in it too) loaded once, before the loop.
#[test]
fn constants_before_loops() {
    let p = parse(
        "let z = pa0: float;
         let s = z;
         let i = z + 6.0;
         while i > 0.0 {
             s = if i > 3.0 { s + 1.0 } else (s + 10.0);
             i = i - 1.0;
         }
         pa0 = s;",
    )
    .unwrap()
    .compile()
    .unwrap();
    assert_eq!(
        p.to_string(),
        "limm.skipinv r0, #0x40c00000
vadd.skipinv r0.x, pa0.xxxx, r0.xxxx
limm.skipinv r1, #0x41200000
limm.skipinv r2, #0xc0400000
vadd.skipinv.tgt _, p0, r0, c0.xxxx
!p0 br #10
vadd.skipinv r2.y, pa0.xxxx, r0.yyyy
vadd.skipinv.tgt _, p0, r0, r2.xxxx
!p0 br #3
vadd.skipinv r4.x, pa0.xxxx, c1.yyyy
mov.skipinv r3, r4
vadd.skipinv r0.x, -c1.yyyy, r0.xxxx
vadd.skipinv.tgt _, p0, r0, c0.xxxx
mov.skipinv pa0, r3
p0 br #-8
"
    );
}

/// Dot products of three and four by dual-issue pairs: the first source into i0 (the pair's
/// `frcp` writing the result's register, written again next), then `vdp`; a negated first
/// source's sign on the second; one copy of a source both read and out of reach (pa1, odd).
#[test]
fn dots() {
    let listing = |src: &str| parse(src).unwrap().compile().unwrap().to_string();
    assert_eq!(
        listing("let a = pa0: vec4; let b = sa0: vec4; pa0 = dot(a, b);"),
        "vmov4.skipinv i0, pa0 + frcp pa0, i1
vdp4.skipinv pa0, i0, sa0 + frcp i1, i2
"
    );
    assert_eq!(
        listing("let a = pa0: vec3; let b = sa4: vec3; pa0 = dot(a, b) + 1.0;"),
        "vmov3.skipinv i0, pa0 + frcp r0, i1
vdp3.skipinv r0, i0, sa4 + frcp i1, i2
vadd.skipinv pa0.x, r0.xxxx, c1.yyyy
"
    );
    assert_eq!(
        listing("let a = pa0: vec4; pa0 = dot(-a, a);"),
        "vmov4.skipinv i0, pa0 + frcp r0, i1
vdp4.skipinv r0, i0, -pa0 + frcp i1, i2
mov.skipinv pa0, r0
"
    );
    assert_eq!(
        listing("let a = pa1: vec4; pa0 = dot(a, a);"),
        "mov.skipinv r0, pa1
mov.skipinv r1, pa2
mov.skipinv r2, pa3
mov.skipinv r3, pa4
vmov4.skipinv i0, r0 + frcp pa0, i1
vdp4.skipinv pa0, i0, r0 + frcp i1, i2
"
    );
}
