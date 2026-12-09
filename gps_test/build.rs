//! Puts `memory.x` on the linker search path, and the GPS chip's ROM patch where `main.rs`
//! includes it: `firmware/gps/47521_A0.bin` at the workspace root, written by
//! `tools/gps_patch.py` from the stock `gpsd` (ignored by git: Broadcom's), or an empty file if
//! it is not there, so the test still builds and says what is missing.

use std::{env, fs, path::PathBuf};

const PATCH: &str = "../firmware/gps/47521_A0.bin";

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    fs::copy("memory.x", out.join("memory.x")).expect("copy memory.x into OUT_DIR");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={PATCH}");
    let bytes = fs::read(PATCH).unwrap_or_default();
    fs::write(out.join("patch.bin"), bytes).expect("write into OUT_DIR");
}
