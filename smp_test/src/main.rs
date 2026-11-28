//! Starts cores 1-3 of the boot cluster, then checks that the four share memory coherently:
//! each adds to one atomic counter, and the total must be exact.
//!
//! Keys afterwards: `r` restart, `d` restart into download mode.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::{BootArgs, console, cpu, mmu, println, smp, soc};

exynos_5410_rs::entry!(main);

const ADDS: u32 = 1_000_000;

static COUNTER: AtomicU32 = AtomicU32::new(0);
static DONE: AtomicU32 = AtomicU32::new(0);

fn secondary(core: usize) -> ! {
    println!("core {} online: {:?}, MPIDR {:#010x}, SCTLR {:#010x}", core, cpu::core_type(), cpu::read_mpidr(), cpu::read_sctlr());
    add();
    DONE.fetch_add(1, Ordering::AcqRel);
    cpu::halt()
}

fn add() {
    for _ in 0..ADDS {
        COUNTER.fetch_add(1, Ordering::Relaxed);
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== smp_test: cluster {}, {:?} ===", cpu::cluster(), cpu::core_type());
    mmu::enable();
    println!("MMU on, ACTLR {:#010x}", cpu::read_actlr());

    let mut started = 1;
    for core in 1..soc::CPU_COUNT {
        println!("core {}: PMU #{} status {:#x} before", core, smp::pmu_index(core), smp::power_status(core));
        let begin = mct.micros();
        match smp::start_cpu(core, secondary) {
            Ok(()) => {
                started += 1;
                println!("core {} started in {} us", core, mct.micros() - begin);
            }
            Err(error) => println!("core {} FAILED: {:?}, PMU status {:#x}, boot address {:#010x}", core, error, smp::power_status(core), smp::boot_address()),
        }
    }

    add();
    let begin = mct.micros();
    while DONE.load(Ordering::Acquire) < started - 1 && mct.micros() - begin < 5_000_000 {
        core::hint::spin_loop();
    }
    let total = COUNTER.load(Ordering::Acquire);
    let want = ADDS * started;
    println!("{} cores, counter {} of {}: {}", started, total, want, if total == want { "OK" } else { "WRONG" });

    println!("smp_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
