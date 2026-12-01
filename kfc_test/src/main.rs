//! The Cortex-A7 cluster, started beside the Cortex-A15s ([`kfc`]).
//!
//! At start: the A7 cluster's power, clock, the SYSRAM boot words, the CCI's snoop controls and
//! `vdd_kfc` (S2MPS11 BUCK6) as SBOOT left them.
//!
//! Measured: SBOOT leaves the A7 cluster's common block and L2 powered, its cores off, KPLL at
//! 600 MHz and BUCK6 at 1.0 V. Cores 1-3 start by the pen in 0.2-0.4 ms each and report
//! Cortex-A7 r0p2 at 600 MHz; core 0 does not arrive by either route.
//!
//! Keys: `p` powers the cluster, `0`-`3` start that A7 core through the secondary cores' pen,
//! `4`-`7` start core n - 4 the way the kernel's switcher does, `m` the mailboxes (twice,
//! 100 ms apart, for the heartbeat's rate), `w`-`z` power A7 core 0-3 off (for one that never
//! arrived), `i` the state again, `r` restart, `d` download mode.
//!
//! A started A7 core writes to its mailbox: word 0 `0xA7A7_000n`, 1 `MIDR`, 2 `MPIDR`, 3
//! `CLIDR`, 4 and 5 `CCSIDR` of L1 D and L2, 6 its clock in MHz measured by its cycle counter
//! against the MCT, then counts in word 7 for ever.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::S2mps11;
use exynos_5410_rs::kfc::{self, Route};
use exynos_5410_rs::{BootArgs, console, cpu, mmu, println};

exynos_5410_rs::entry!(main);

/// `S2MPS11_REG_B6CTRL1`: buck 6's control register, its voltage register after it.
const REG_B6CTRL1: u8 = 0x33;

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== kfc_test ===");
    mmu::enable();
    println!("running on {:?}, MPIDR {:#010x}", cpu::core_type(), cpu::read_mpidr());

    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let mut buck6 = [0u8; 2];
    match pmic.read_many(REG_B6CTRL1, &mut buck6) {
        Ok(()) => println!(
            "vdd_kfc (BUCK6): control {:#04x} (mode {}), {} uV",
            buck6[0],
            buck6[0] >> 6,
            600_000 + u32::from(buck6[1]) * 6250
        ),
        Err(error) => println!("vdd_kfc (BUCK6): read failed: {:?}", error),
    }
    print_state("as SBOOT left it");

    println!(
        "\nkfc_test ready. Keys: p power, 0-3 start by pen, 4-7 start by switch, w-z power off, m mailboxes, i state, r restart, d download"
    );
    let uart = console::uart();
    loop {
        let key = uart.read_byte();
        match key {
            b'p' => {
                let begin = mct.micros();
                let result = kfc::power_cluster();
                println!("power_cluster: {:?} in {} us", result, mct.micros() - begin);
                print_state("after power_cluster");
            }
            key @ b'0'..=b'7' => {
                let core = usize::from(key - b'0') % 4;
                let route = if key < b'4' { Route::Pen } else { Route::Switch };
                let begin = mct.micros();
                let result = kfc::start_core(core, little, route);
                println!("start_core({}, {:?}): {:?} in {} us", core, route, result, mct.micros() - begin);
                mct.delay_ms(50);
                print_mailboxes(mct);
                print_state("after start_core");
            }
            key @ b'w'..=b'z' => {
                let core = usize::from(key - b'w');
                println!("power_off_core({}): {:x?}", core, kfc::power_off_core(core));
            }
            b'm' => print_mailboxes(mct),
            b'i' => print_state("now"),
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}

fn print_state(label: &str) {
    let s = kfc::state();
    println!("--- {}", label);
    println!(
        "A7 cluster: COMMON cfg {:#x} status {:#x}, L2 status {:#x}; A15 cluster: {:#x} {:#x} {:#x}",
        s.common.0, s.common.1, s.common.2, s.common_a15.0, s.common_a15.1, s.common_a15.2
    );
    for (core, (config, status)) in s.cores.iter().enumerate() {
        println!(
            "A7 core {}: PMU cfg {:#x} status {:#x}; CPU_STATE {:#x}, GIC {:#x}, online {}",
            core,
            config,
            status,
            s.cpu_state[core],
            s.gic_state[core],
            kfc::is_online(core)
        );
    }
    println!(
        "KPLL_CON0 {:#010x} CLK_SRC_KFC {:#010x} CLK_MUX_STAT_KFC {:#010x} CLK_DIV_KFC0 {:#010x}: kfcclk {} Hz",
        s.clock[0],
        s.clock[1],
        s.clock[2],
        s.clock[3],
        kfc::kfc_hz()
    );
    println!(
        "SYSRAM +0x18 {:#010x} +0x1C {:#010x}; CCI snoop A7 {:#x} A15 {:#x}; PMU_SPARE2 {:#x}",
        s.switch_and_pen.0, s.switch_and_pen.1, s.cci.0, s.cci.1, s.spare2
    );
}

fn print_mailboxes(mct: Mct) {
    let before: [u32; 4] = core::array::from_fn(|core| kfc::mailbox(core).read(7));
    mct.delay_ms(100);
    for (core, &first) in before.iter().enumerate() {
        let mailbox = kfc::mailbox(core);
        if mailbox.read(0) == 0 {
            continue;
        }
        let words: [u32; 7] = core::array::from_fn(|index| mailbox.read(index));
        let now = mailbox.read(7);
        println!(
            "A7 core {}: {:#010x} MIDR {:#010x} MPIDR {:#010x} CLIDR {:#010x} L1D {:#010x} L2 {:#010x}, {} MHz; heartbeat {} (+{} in 100 ms)",
            core,
            words[0],
            words[1],
            words[2],
            words[3],
            words[4],
            words[5],
            words[6],
            now,
            now.wrapping_sub(first)
        );
    }
}

/// Runs on an A7 core, MMU and data cache off: reports, then counts.
fn little(core: usize) -> ! {
    let mailbox = kfc::mailbox(core);
    mailbox.write(1, cpu::read_midr());
    mailbox.write(2, cpu::read_mpidr());
    mailbox.write(3, cpu::read_clidr());
    mailbox.write(4, cpu::read_ccsidr(0, false));
    mailbox.write(5, cpu::read_ccsidr(1, false));
    mailbox.write(0, 0xA7A7_0000 | core as u32);
    let mct = Mct::new();
    cpu::start_cycle_counter();
    let begin = cpu::read_cycle_counter();
    mct.delay_ms(10);
    mailbox.write(6, cpu::read_cycle_counter().wrapping_sub(begin) / 10_000);
    let mut count: u32 = 0;
    loop {
        count = count.wrapping_add(1);
        mailbox.write(7, count);
    }
}
