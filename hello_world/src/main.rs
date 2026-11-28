//! Console test: prints a banner and echoes what it receives. `r` restarts, `d` restarts into
//! download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::{BootArgs, console, cpu, println};

exynos_5410_rs::entry!(main);

fn main(args: BootArgs) -> ! {
    println!("\nHello from Rust on the Exynos 5410!");
    println!("r0 {:#x}  r1 {:#x}  r2 {:#x}  loaded at {:#x}", args.r0, args.r1, args.r2, args.load_addr);
    println!("entry mode {:?}, cluster {} core {} ({:?})", cpu::Mode::from_psr(cpu::entry_cpsr()), cpu::cluster(), cpu::id(), cpu::core_type());
    println!("Type to echo; r restarts, d restarts into download mode.");
    let uart = console::uart();
    loop {
        let byte = uart.read_byte();
        match byte {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            b'\r' => println!(),
            other => uart.write_byte(other),
        }
    }
}
