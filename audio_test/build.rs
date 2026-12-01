//! Puts `memory.x` on the linker search path, and the Audience ES325's firmware where `main.rs`
//! includes it: copied from `firmware/audio/es325_fw.bin` at the workspace root (ignored by git:
//! Audience's file is not in the repository; Android's `/system/vendor/firmware/es325_fw.bin`),
//! or an empty file if it is not there.

use std::{env, fs, path::PathBuf};

const FIRMWARE: &str = "../firmware/audio/es325_fw.bin";

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    fs::copy("memory.x", out.join("memory.x")).expect("copy memory.x into OUT_DIR");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={}", FIRMWARE);
    fs::write(out.join("es325_fw.bin"), fs::read(FIRMWARE).unwrap_or_default()).expect("write into OUT_DIR");
}
