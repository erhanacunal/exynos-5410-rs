//! Puts `memory.x` on the linker search path; copies the GPU's stock programs from
//! `firmware/sgx/` (written by `tools/sgx_blobs.py`, ignored by git: they are Imagination's) where
//! `main.rs` includes them, or empty files if they are not there (the app then says what is
//! missing); and compiles the cube's programs with `exynos_5410_usc` on the host into
//! `shaders.rs`.

use std::fmt::Write;
use std::{env, fs, path::PathBuf};

use exynos_5410_usc::Program;

const FILES: [&str; 18] = [
    "pbuKernelProgram.bin",
    "pbSlaveuKernelProgram.bin",
    "g_pui32PDSUKERNEL_INIT_PRIM1.bin",
    "g_pui32PDSUKERNEL_INIT_SEC.bin",
    "g_pui32PDSUKERNEL_INIT_PRIM2.bin",
    "g_pui32PDSUKERNEL_EVENTS.bin",
    "g_pui32PDSSLAVE_UKERNEL_EVENTS.bin",
    "g_pui32PDSUKERNEL_LB.bin",
    "pbUSEProgramVDMContextStore.bin",
    "g_pui32PDSVDMCONTEXT_STORE.bin",
    "pbUSEProgramTAStateRestore.bin",
    "g_pui32PDSTASTATERESTORE.bin",
    "pbUSEProgramTASARestore.bin",
    "g_pui32PDSTASARESTORE.bin",
    "aui32ClipperBugVDMStream.bin",
    "aui32ClipperBugPDSProgram.bin",
    "pbuClipperBugUSEProgram.bin",
    "g_pui32PDSPixelEvent.bin",
];

/// The cube's vertex program. The vertex (`main.rs`'s `LAYOUT`): the position in pa0..pa2,
/// the normal in pa4..pa6, the texture coordinates in pa8, pa9. The uniforms: the matrix to
/// clip space in sa0..sa15 (by columns), the model's turn by columns in sa16, sa20, sa24, the
/// direction towards the light (times its strength) in sa28..sa30, the ambient light in sa32.
/// Out: the position, then one varying of 3 floats: u, v and the light on the vertex.
const VERTEX: &str = "
    let p = pa0: vec3;
    o0 = sa12: vec4 + sa0: vec4 * p.x + sa4: vec4 * p.y + sa8: vec4 * p.z;
    let n = pa4: vec3;
    let m = sa16: vec3 * n.x + sa20: vec3 * n.y + sa24: vec3 * n.z;
    let d = max(dot(m, sa28: vec3), 0.0) + sa32: float;
    o4 = pa8: float; o5 = pa9: float; o6 = d;
";

/// The cube's pixel program: the varying in pa0..pa2 (pa3 its 1.0), the texture's state at
/// sa0; the texel times the light, opaque.
const PIXEL: &str = "
    let texel = unpack(sample(pa0: vec2, 0));
    let c = texel.xyz * pa2: float;
    pa0 = pack(vec(c.x, c.y, c.z, 1.0));
";

fn compile(name: &str, src: &str) -> Program {
    let builder = exynos_5410_usc::parse(src).unwrap_or_else(|e| panic!("{name}: {e}"));
    builder.compile().unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn words(s: &mut String, name: &str, p: &Program) {
    write!(s, "/// Compiled:\n///\n{}", p.to_string().lines().map(|l| format!("///     {l}\n")).collect::<String>())
        .unwrap();
    writeln!(s, "pub const {name}: Code = Code {{ words: &{:#010x?}, temps: {} }};\n", p.words(), p.temps()).unwrap();
}

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    fs::copy("memory.x", out.join("memory.x")).expect("copy memory.x into OUT_DIR");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");

    let folder = PathBuf::from("../firmware/sgx");
    println!("cargo:rerun-if-changed=../firmware/sgx");
    for name in FILES {
        let source = folder.join(name);
        println!("cargo:rerun-if-changed={}", source.display());
        let bytes = fs::read(&source).unwrap_or_default();
        fs::write(out.join(name), bytes).expect("write into OUT_DIR");
    }

    println!("cargo:rerun-if-changed=../exynos_5410_usc/src");
    println!("cargo:rerun-if-changed=../exynos_5410_usse/src");
    let mut s = String::from("// Written by build.rs from exynos_5410_usc's output.\n\n");
    words(&mut s, "VERTEX", &compile("vertex", VERTEX));
    words(&mut s, "PIXEL", &compile("pixel", PIXEL));
    fs::write(out.join("shaders.rs"), s).expect("write shaders.rs");
}
