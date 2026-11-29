//! Puts `memory.x` on the linker search path, and the WiFi chip's firmware and NVRAM where
//! `main.rs` includes them: copied from `firmware/wifi/` at the workspace root (ignored by git:
//! Broadcom's files are not in the repository), or empty files if they are not there, so the
//! test still builds and says what is missing.

use std::{env, fs, path::PathBuf};

/// The B0 chip's files, as `/system/etc/wifi/` holds them, and the network to join: its name and
/// passphrase on two lines.
const FILES: [&str; 3] = ["bcmdhd_sta.bin", "nvram_net.txt", "network.txt"];

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    fs::copy("memory.x", out.join("memory.x")).expect("copy memory.x into OUT_DIR");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");

    let folder = PathBuf::from("../firmware/wifi");
    println!("cargo:rerun-if-changed=../firmware/wifi");
    for name in FILES {
        let source = folder.join(name);
        println!("cargo:rerun-if-changed={}", source.display());
        let bytes = fs::read(&source).unwrap_or_default();
        fs::write(out.join(name), bytes).expect("write into OUT_DIR");
    }
}
