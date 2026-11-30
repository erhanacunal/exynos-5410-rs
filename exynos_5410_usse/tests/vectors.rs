//! The assembler against words from `libusc`'s, without the blob: `libusc_vectors.txt` is
//! what `tools/usse diff --vectors` wrote (random instructions both assemblers agreed on),
//! and the cases below are those the GPU programs were first written with.
//!
//!     cargo test -p exynos_5410_usse --target host-tuple

use exynos_5410_usse::{
    Bank, Chan, Cond, Inst, Op, Operand, Swizzle, Test, assemble, decode, disassemble, encode, parse,
};

fn words(text: &str) -> [u32; 2] {
    let inst = parse(text)
        .unwrap_or_else(|e| panic!("{text}: {e}"))
        .expect("an instruction");
    encode(&inst).unwrap_or_else(|e| panic!("{text}: {e}"))
}

#[test]
fn libusc_corpus() {
    let corpus = include_str!("libusc_vectors.txt");
    let mut n = 0;
    for line in corpus.lines() {
        let (text, expect) = line.split_once(';').expect("text ; words");
        let expect: Vec<u32> = expect
            .split_whitespace()
            .map(|w| u32::from_str_radix(w, 16).unwrap())
            .collect();
        assert_eq!(words(text.trim())[..], expect[..], "{text}");
        // And it prints back the same.
        assert_eq!(
            parse(text.trim()).unwrap().unwrap().to_string(),
            text.trim()
        );
        n += 1;
    }
    assert!(n > 1000);
}

#[test]
fn first_programs() {
    // limm, mov: what drivers::usse checked at compile time.
    assert_eq!(
        words("limm.skipinv r0, #0x3f000000"),
        [0x0000_0000, 0xFCA0_F180]
    );
    assert_eq!(words("limm.skipinv r5, #-0.25"), [0x00A0_0000, 0xFCA2_F140]);
    assert_eq!(
        words("limm.skipinv r7, #0xdeadbeef"),
        [0x00ED_BEEF, 0xFCA3_7150]
    );
    assert_eq!(words("limm.skipinv o3, #1.0"), [0x0060_0000, 0xFCA0_F1C1]);
    assert_eq!(words("limm.skipinv pa2, #1.0"), [0x0040_0000, 0xFCA0_F1C2]);
    assert_eq!(words("mov.skipinv o2, pa2"), [0xA040_0100, 0x5081_0009]);
    assert_eq!(words("mov.skipinv o7, r3"), [0x20E0_0180, 0x5081_0009]);
    assert_eq!(words("mov.skipinv r6, pa5"), [0xA0C0_0280, 0x5081_0008]);
    assert_eq!(words("mov.skipinv pa3, r1"), [0x2060_0080, 0x5081_000A]);
    // vmad: the vertex transform and the colour transform.
    assert_eq!(
        words("vmad.skipinv r8.xy, pa0, r0, r4"),
        [0x0100_0002, 0x00A0_9184]
    );
    assert_eq!(
        words("vmad.skipinv r10, pa2, r2, r6"),
        [0x0140_1043, 0x00A0_9184]
    );
    assert_eq!(
        words("vmad.skipinv r6, r0, pa0.xxxx, r4"),
        [0x80C0_0002, 0x00A0_8180]
    );
    assert_eq!(
        words("vmad.skipinv o0, r2, pa0.yyyy, r6"),
        [0x8010_1003, 0x00A0_8181]
    );
    assert_eq!(
        words("vmad.skipinv r2.x, pa4.zzzz, r8.wwww, pa2.yyyy"),
        [0x2078_2101, 0x0080_2084]
    );
    assert_eq!(
        words("vmad.skipinv o4.y, r10.wwww, pa6.zzzz, r12.xxxx"),
        [0x80AC_50C6, 0x0080_0101]
    );
    // vmad with uniforms in the secondary attributes (`usse check`: libusc's words).
    let uniforms = [
        (
            "vmad.skipinv r0.xy, pa0.xxxx, sa0, sa4",
            [0xF000_0002, 0x0080_9184],
        ),
        (
            "vmad.skipinv o0.xy, pa0.yyyy, sa2, r0",
            [0xC004_0040, 0x0080_9185],
        ),
        (
            "vmad.skipinv r0.xy, pa0, sa0, sa4",
            [0xF000_0002, 0x00A0_9184],
        ),
        (
            "vmad.skipinv r2.xy, pa2, sa2, sa6",
            [0xF040_1043, 0x00A0_9184],
        ),
        (
            "vpcku8f32.skipinv.scale pa0, r0, r2, xyzw",
            [0x001D_8002, 0x4080_0C3E],
        ),
    ];
    for (text, w) in uniforms {
        assert_eq!(words(text), w, "{text}");
    }
    // vpcku8f32 with the scale.
    assert_eq!(
        words("vpcku8f32.skipinv.scale o0, pa0, pa2, xyzw"),
        [0xA01D_8002, 0x4080_0C3D]
    );
    assert_eq!(
        words("vpcku8f32.skipinv.scale.f2 o0, pa0, pa2, xyzw"),
        [0xA01D_8002, 0x4090_0C3D]
    );
    assert_eq!(
        words("vpcku8f32.skipinv.scale o0, pa0, pa2, wzyx"),
        [0xA006_4083, 0x4080_0C3D]
    );
    assert_eq!(
        words("vpcku8f32.skipinv.scale pa1, pa6, r2, wzyx"),
        [0x8026_4383, 0x4080_0C3E]
    );
    // The clear's emit (libGLESv2's words, which libusc's assembler gives too) and the
    // end of its pixel program.
    assert_eq!(
        words("emitvertex.freep.end #0, #0"),
        [0xA020_0000, 0xFB27_5000]
    );
    assert_eq!(words("mov.end o0, pa0"), [0xA000_0000, 0x5005_0009]);
    assert_eq!(words("phas.end #0, #0"), [0xA000_0000, 0xFA4B_0000]);
}

#[test]
fn samples() {
    // From the probes of libusc's assembler (docs/usse.md).
    let cases = [
        (
            "smp2d.skipinv r0, pa0, sa0, drc0",
            [0xE000_0000, 0xE081_0404],
        ),
        (
            "smp2d.skipinv.f32 r0, pa0, sa0, drc0",
            [0xE000_0000, 0xE081_C404],
        ),
        (
            "smp2d.skipinv.f16 r0, pa0, sa0, drc0",
            [0xE000_0000, 0xE081_8404],
        ),
        (
            "smp2d.skipinv r0, pa0.f16, sa0, drc0",
            [0xE000_0000, 0xE081_040C],
        ),
        (
            "smp2d.skipinv r0, pa0.c10, sa0, drc0",
            [0xE000_0000, 0xE081_0414],
        ),
        (
            "smp1d.skipinv r0, pa0, sa0, drc0",
            [0xE000_0000, 0xE081_0004],
        ),
        (
            "smp3d.skipinv r0, pa0, sa0, drc0",
            [0xE000_0000, 0xE081_0804],
        ),
        (
            "smp2dbias.skipinv r0, pa0, sa0, r0, drc0",
            [0xC000_0000, 0xE080_0504],
        ),
        (
            "smp2dreplace.skipinv r0, pa0, sa0, r0, drc0",
            [0xC000_0000, 0xE080_0604],
        ),
        (
            "smp2dgrad.skipinv r0, pa0, sa0, r0, drc0",
            [0xC000_0000, 0xE080_0704],
        ),
        (
            "smp2dbias.skipinv r0, pa0, sa0, pa0, drc0",
            [0xE000_0000, 0xE080_0504],
        ),
        (
            "smp2dbias.skipinv r0, pa0, sa0, #0, drc0",
            [0xE000_0000, 0xE081_0504],
        ),
        (
            "smp2d.skipinv.data.info r0, pa0, sa0, drc0",
            [0xE000_0000, 0xE081_0464],
        ),
    ];
    for (text, w) in cases {
        assert_eq!(words(text), w, "{text}");
    }
}

#[test]
fn builders_match_text() {
    let i = Inst::new(
        Op::Vmad,
        &[
            Operand::r(6).mask(3),
            Operand::r(0),
            Operand::pa(0).swz(Swizzle::XXXX),
            Operand::r(4),
        ],
    )
    .with(exynos_5410_usse::Mods::SKIPINV);
    assert_eq!(
        encode(&i).unwrap(),
        words("vmad.skipinv r6.xy, r0, pa0.xxxx, r4")
    );
    assert_eq!(i.to_string(), "vmad.skipinv r6, r0, pa0.xxxx, r4");
    assert_eq!(Operand::new(Bank::Imm, 3), Operand::imm(3));
}

#[test]
fn whole_program() {
    let src = "
        ; the colour transform's core
        vmad.skipinv r8.xy, pa0, r0, r4     // red, green
        vmad.skipinv r10.xy, pa2, r2, r6
        vpcku8f32.skipinv.scale pa0, r8, r10, xyzw
    ";
    let mut out = [0u32; 8];
    assert_eq!(assemble(src, &mut out), Ok(6));
    assert_eq!(out[4..6], [0x001D_840A, 0x4080_0C3E]);
    let e = assemble("vmad r9, r0, r0, r0", &mut out).unwrap_err();
    assert_eq!((e.line, e.error.arg), (1, Some(0)));
}

#[test]
fn tests() {
    // Probed from libusc: vadd's test, its result written and the predicate p0.
    assert_eq!(words("vadd.tgt r0, p0, r2, r4"), [0x0010_8082, 0x4800_8A80]);
    // r2 < r4 into p0, the difference not written (vadd with -b is libusc's VSUB).
    assert_eq!(words("vadd.tlt _, p0, r2, -r4"), [0x0003_8082, 0x4808_8681]);
    let built = Inst::new_test(
        Op::Vadd,
        Test {
            cond: Cond::Lt,
            chan: Chan::C0,
        },
        &[
            Operand::discard(),
            Operand::p(0),
            Operand::r(2),
            Operand::r(4).neg(),
        ],
    );
    assert_eq!(parse("vadd.tlt _, p0, r2, -r4").unwrap(), Some(built));
    assert_eq!(built.to_string(), "vadd.tlt _, p0, r2, -r4");
    // Each channel to its own predicate: only into p0.
    assert!(encode(&parse("vmul.teq.perchan r0, p1, r2, r4").unwrap().unwrap()).is_err());
    assert!(parse("vmul.perchan r0, r2, r4").is_err());
}

#[test]
fn labels() {
    let src = "
    start:
        vadd.tlt _, p0, pa0, -pa2       ; 0
        p0 br skip                      ; 1: two on, to 3
        limm pa0, #0                    ; 2
    skip: ba start                      ; 3: to 0
        br.anyinst start                ; 4: four back
    ";
    let mut out = [0u32; 10];
    assert_eq!(assemble(src, &mut out), Ok(10));
    assert_eq!(out[2..4], [0x0000_0002, 0xF900_0040]);
    assert_eq!(out[6..8], [0x0000_0000, 0xF800_0000]);
    assert_eq!(out[8..10], [0x002F_FFFC, 0xF800_0040]);
    // A single line's branch prints and parses with its offset.
    assert_eq!(words("br #-4"), [0x000F_FFFC, 0xF800_0040]);
    assert_eq!(
        parse("br.anyinst #-4").unwrap().unwrap().to_string(),
        "br.anyinst #-4"
    );
    assert!(parse("br start").is_err());
    let line = |src| assemble(src, &mut [0u32; 10]).unwrap_err().line;
    assert_eq!(line("a: mov r0, r1\na: br a"), 2);
    assert_eq!(line("br nowhere"), 1);
    // .anyinst only without a predicate.
    assert!(encode(&parse("p0 br.anyinst #1").unwrap().unwrap()).is_err());
}

/// Every word pair of the corpus decodes to an instruction that encodes to the same words and
/// prints a text that parses back to it; most decode to the very text they came from.
#[test]
fn decode_corpus() {
    let corpus = include_str!("libusc_vectors.txt");
    let (mut n, mut same) = (0, 0);
    for line in corpus.lines() {
        let (text, expect) = line.split_once(';').expect("text ; words");
        let w: Vec<u32> = expect
            .split_whitespace()
            .map(|w| u32::from_str_radix(w, 16).unwrap())
            .collect();
        let w = [w[0], w[1]];
        let i = decode(w).unwrap_or_else(|e| panic!("{text}: {e}"));
        assert_eq!(encode(&i), Ok(w), "{text} decoded as {i}");
        let back = i.to_string();
        assert_eq!(parse(&back), Ok(Some(i)), "{text} decoded as {back}");
        if back == text.trim() {
            same += 1;
        } else if std::env::var("SHOW").is_ok() {
            println!("{:<56} -> {back}", text.trim());
        }
        n += 1;
    }
    // The rest are other spellings of the same words: a mask that is the default (`.x`),
    // `.rpt1`, lanes a pack does not write, `-b` for `-a`, `.nosched` on a pair.
    println!("{same} of {n} decoded to their own text");
    assert_eq!(n, corpus.lines().count());
}

#[test]
fn disassemble_program() {
    let src = "
    start:
        vadd.tlt _, p0, pa0, -pa2
        p0 br skip
        limm pa0, #0
    skip: ba start
        br.anyinst start
        br #100
        emitvertex.freep.end #0, #0
    ";
    let mut words = [0u32; 16];
    assert_eq!(assemble(src, &mut words), Ok(14));
    // And a pair of words that is no instruction.
    words[14..].copy_from_slice(&[0xFFFF_FFFF, 0xFFFF_FFFF]);
    let mut out = String::new();
    assert_eq!(disassemble(&words, false, &mut out), Ok(1));
    assert_eq!(
        out,
        "l0:\n    vadd.tlt _, p0, pa0, -pa2\n    p0 br l3\n    limm pa0, #0\nl3:\n    ba l0\n    \
         br.anyinst l0\n    br #100\n    emitvertex.freep.end #0, #0\n    .words 0xffffffff, 0xffffffff\n"
    );
    // The listing assembles back to the same words, the unknown pair too.
    let mut again = [0u32; 16];
    assert_eq!(assemble(&out, &mut again), Ok(16));
    assert_eq!(again, words);
    assert!(parse(".words 1, 2").is_err());
    assert_eq!(assemble(".words 1", &mut again).unwrap_err().line, 1);
    // With the words.
    let mut out = String::new();
    disassemble(&words[..4], true, &mut out).unwrap();
    assert_eq!(
        out,
        "    vadd.tlt _, p0, pa0, -pa2                        ; a0038001 48088681\n    \
         p0 br #2                                         ; 00000002 f9000040\n"
    );
}
