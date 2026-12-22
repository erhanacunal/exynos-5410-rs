//! Puts `memory.x` on the linker search path, and the WiFi chip's firmware and NVRAM where
//! `net.rs` includes them: copied from `firmware/wifi/` at the workspace root (ignored by git:
//! Broadcom's files are not in the repository), or empty files if they are not there, so
//! `uart_boot` still builds, for the UART alone, or for WiFi from USERDATA's own copies.
//! `UART_BOOT_BUILT_IN=0` leaves them out even when they are there.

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
    println!("cargo:rerun-if-env-changed=UART_BOOT_BUILT_IN");
    // `charge.rs`: 1 shows the charging screen at every power-on, to try it from RAM.
    println!("cargo:rerun-if-env-changed=UART_BOOT_CHARGE");
    let built_in = env::var("UART_BOOT_BUILT_IN").map_or(true, |value| value != "0");
    for name in FILES {
        let source = folder.join(name);
        println!("cargo:rerun-if-changed={}", source.display());
        let bytes = if built_in { fs::read(&source).unwrap_or_default() } else { Vec::new() };
        fs::write(out.join(name), bytes).expect("write into OUT_DIR");
    }
}
