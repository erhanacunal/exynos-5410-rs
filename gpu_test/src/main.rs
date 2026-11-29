//! Phase G0 of the PowerVR SGX544MP3 (`docs/PLAN.md`): wakes it and reads who it is.
//!
//! 1. The state as the bootloader leaves it: `vdd_g3d` (S2MPS11 BUCK4, read only), the G3D
//!    power domain, the CMU registers of its clocks.
//! 2. VPLL at 350 MHz, the clock path to the GPU, the power domain on.
//! 3. The master's ID registers; init script part 1 (without it the cores' clocks are off and
//!    any access to them stops the bus); the MP reset; then the master's and each
//!    core's `CORE_ID` and `CORE_REVISION`, `MASTER_CORE`, each core's clock gating and BIF
//!    status. The registers below 0x4000 are never read: that stops the bus
//!    ([`sgx::FIRST_READABLE`]).
//!
//! No microkernel, no GPU MMU: nothing runs on the GPU. Keys afterwards: `r` restart,
//! `d` restart into download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::{self, S2mps11};
use exynos_5410_rs::drivers::sgx::{self, CoreId, Revision};
use exynos_5410_rs::{BootArgs, console, println};

exynos_5410_rs::entry!(main);

fn main(_args: BootArgs) -> ! {
    Mct::new().start();
    println!("\n=== gpu_test ===");

    let pmic = S2mps11::new();
    pmic.bus().init(exynos_5410_rs::drivers::hsi2c::DEFAULT_SPEED_HZ);
    match pmic.buck(s2mps11::BUCK_G3D) {
        Ok(buck) => println!(
            "vdd_g3d BUCK{}: ctrl {:#04x} {:?}, selector {:#04x}, {}.{:03} mV",
            buck.number, buck.control, buck.mode, buck.selector, buck.microvolts / 1000, buck.microvolts % 1000
        ),
        Err(error) => println!("vdd_g3d BUCK4: read failed: {:?}", error),
    }

    print_power("as found");
    print_clocks("as found");
    if sgx::is_powered() {
        print_ids("as found", false);
    }

    match sgx::start_vpll() {
        Ok(()) => println!("VPLL started"),
        Err(error) => {
            println!("VPLL: {:?}", error);
            done()
        }
    }
    sgx::clocks_on();
    print_clocks("clocks on");
    match sgx::power_on() {
        Ok(()) => println!("G3D power domain on"),
        Err(error) => {
            println!("G3D power domain: {:?}", error);
            print_power("after the attempt");
            done()
        }
    }
    print_power("powered");
    print_ids("before the reset", false);

    print_master_clocks("before part 1");
    sgx::init_part1();
    print_master_clocks("after part 1");
    sgx::reset();
    println!("MP reset done");
    print_ids("after the reset", true);
    for (name, offset) in [
        ("MASTER_SOFT_RESET", sgx::MASTER_SOFT_RESET),
        ("MASTER_SLC_CTRL", sgx::MASTER_SLC_CTRL),
        ("MASTER_SLC_BYPASS", sgx::MASTER_SLC_CTRL_BYPASS),
    ] {
        println!("  {:18} {:#010x}", name, sgx::read(offset).unwrap_or(0));
    }
    print_master_clocks("after the reset");
    for core in 0..sgx::CORES {
        let reg = |offset| sgx::read(sgx::core_reg(offset, core)).unwrap_or(0);
        println!(
            "  core {}: CLKGATECTL {:#010x} CLKGATECTL2 {:#010x} CLKGATESTATUS {:#010x} BIF_CTRL {:#010x} BIF_INT_STAT {:#010x} BIF_FAULT {:#010x}",
            core, reg(sgx::CLKGATECTL), reg(sgx::CLKGATECTL2), reg(sgx::CLKGATESTATUS), reg(sgx::BIF_CTRL), reg(sgx::BIF_INT_STAT), reg(sgx::BIF_FAULT)
        );
    }
    done()
}

fn print_master_clocks(when: &str) {
    println!("master clock gating ({}):", when);
    for (name, offset) in [
        ("MASTER_CORE", sgx::MASTER_CORE),
        ("MASTER_CLKGATECTL", sgx::MASTER_CLKGATECTL),
        ("MASTER_CLKGATESTATUS", sgx::MASTER_CLKGATESTATUS),
        ("MASTER_CLKGATECTL2", sgx::MASTER_CLKGATECTL2),
        ("MASTER_CLKGATESTATUS2", sgx::MASTER_CLKGATESTATUS2),
    ] {
        println!("  {:22} {:#010x}", name, sgx::read(offset).unwrap_or(0));
    }
}

fn print_power(when: &str) {
    let (config, status) = sgx::power_registers();
    println!("G3D power ({}): CONFIGURATION {:#010x}, STATUS {:#010x}, {}", when, config, status, if sgx::is_powered() { "on" } else { "off" });
}

fn print_clocks(when: &str) {
    println!("G3D clocks ({}): sclk_g3d_core {} Hz", when, sgx::core_clock_hz());
    for (name, value) in sgx::clock_registers() {
        println!("  {:10} {:#010x}", name, value);
    }
}

/// The master's IDs, and with `cores` each core's (only after the reset: before it the cores
/// may be held in reset by whatever ran before).
fn print_ids(when: &str, cores: bool) {
    println!("GPU IDs ({}):", when);
    let master = (sgx::read(sgx::MASTER_CORE_ID), sgx::read(sgx::MASTER_CORE_REVISION));
    print_id("master", master.0, master.1);
    if !cores {
        return;
    }
    for core in 0..sgx::CORES {
        let id = sgx::read(sgx::core_reg(sgx::CORE_ID, core));
        let revision = sgx::read(sgx::core_reg(sgx::CORE_REVISION, core));
        let name = ["core 0", "core 1", "core 2"][core];
        print_id(name, id, revision);
    }
}

fn print_id(name: &str, id: Option<u32>, revision: Option<u32>) {
    let (Some(id), Some(revision)) = (id, revision) else {
        println!("  {:7} (power off)", name);
        return;
    };
    let id = CoreId::decode(id);
    let revision = Revision::decode(revision);
    println!(
        "  {:7} CORE_ID {:#010x} (id {:#06x}, cores {}, slc {}, multi {}), REVISION {:#010x} ({}.{}.{}, designer {:#04x})",
        name, id.raw, id.id, id.cores, id.slc, id.multi as u8, revision.raw, revision.major, revision.minor, revision.maintenance, revision.designer
    );
}

fn done() -> ! {
    println!("gpu_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
