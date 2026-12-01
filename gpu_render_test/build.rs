//! Puts `memory.x` on the linker search path, and the GPU's programs where `main.rs` includes
//! them: copied from `firmware/sgx/` at the workspace root (written by `tools/sgx_blobs.py` from `libsrv_init.so` and `libsrv_um.so`
//! and ignored by git: they are Imagination's), or empty files if they are not there, so the
//! test still builds and says what is missing.
//!
//! And the programs `exynos_5410_usc` compiles (`compiled.rs`): on the host, since the
//! compiler's tables do not fit the phone's stack.

use std::{env, fs, path::PathBuf};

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
    println!("cargo:rerun-if-changed=compiled.rs");
    fs::write(out.join("compiled.rs"), compiled::source()).expect("write compiled.rs");
}

#[path = "compiled.rs"]
mod compiled;
