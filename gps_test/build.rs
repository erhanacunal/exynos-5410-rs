//! Puts `memory.x` on the linker search path, and the GPS chip's ROM patch where `main.rs`
//! includes it: `firmware/gps/47521_A0.bin` at the workspace root, written by
//! `tools/gps_patch.py` from the stock `gpsd` (ignored by git: Broadcom's), or an empty file if
//! it is not there, so the test still builds and says what is missing. The same for gpsd's
//! start-up, `firmware/gps/startup.bin` (`tools/gps_startup.py` from a `gps_bridge.py` log).

use std::{env, fs, path::PathBuf};

const PATCH: &str = "../firmware/gps/47521_A0.bin";
const STARTUP: &str = "../firmware/gps/startup.bin";

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    fs::copy("memory.x", out.join("memory.x")).expect("copy memory.x into OUT_DIR");
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={PATCH}");
    println!("cargo:rerun-if-changed={STARTUP}");
    for (from, to) in [(PATCH, "patch.bin"), (STARTUP, "startup.bin")] {
        let bytes = fs::read(from).unwrap_or_default();
        fs::write(out.join(to), bytes).expect("write into OUT_DIR");
    }
}
