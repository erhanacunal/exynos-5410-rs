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
//! arrived), `i` the state again, `v` voltage scaling on or off ([`kfcfreq`]), `s` every
//! allowed rate up and down with the running cores' measured clocks, `a` all of it (cores 1-3,
//! scaling on, the sweep), `r` restart, `d` download mode (both with SBOOT's voltage back).
//!
//! A started A7 core writes to its mailbox: word 0 `0xA7A7_000n`, 1 `MIDR`, 2 `MPIDR`, 3
//! `CLIDR`, 4 and 5 `CCSIDR` of L1 D and L2, then for ever: a block of register-only work
//! ([`energy::spin`], 3-20 ms by the rate), word 6 its clock in MHz measured over the block by
//! its cycle counter against the MCT, word 7 the count of blocks. While the A15s post
//! [`energy::MODE_IDLE`] in word 8 it waits in `wfe` instead.
//!
//! `8` probes the kernel's switch handshake for A7 core 0 ([`kfc::probe_switch`]), `9` the
//! same with `WAIT_FOR_OB_L2FLUSH`; A15 core 0 stays up in both.
//!
//! `e` measures what the A7s cost at each rate ([`energy`]).

#![no_std]
#![no_main]

use exynos_5410_rs::asv::Asv;
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::{BUCK_KFC, REG_B6CTRL1, S2mps11};
use exynos_5410_rs::kfc::{self, Route};
use exynos_5410_rs::{BootArgs, console, cpu, kfcfreq, mmu, print, println};

mod energy;

exynos_5410_rs::entry!(main);

/// How long each rate of the sweep holds, in ms: several of the cores' 10 ms measurements.
const HOLD_MS: u64 = 200;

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

    let asv = Asv::read();
    println!(
        "ASV group {} (speed group {}), A7 offsets {:?} (CHIP_ID4 {:#010x})",
        asv.group, asv.speed_group, asv.kfc_offsets, asv.chip_id4
    );
    print!("A7 table (MHz:mV):");
    for level in &kfcfreq::LEVELS {
        print!(" {}:{}", level.mhz, asv.kfc_microvolts(level.mhz).unwrap_or(0) / 1000);
    }
    println!();
    println!("kfcfreq::init: {:?} MHz ceiling; registers {:x?}", kfcfreq::init(), kfcfreq::registers());

    println!(
        "\nkfc_test ready. Keys: p power, 0-3 start by pen, 4-7 start by switch, w-z power off, m mailboxes, i state, v scaling, s sweep, a all, e energy, r restart, d download"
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
            b'v' => toggle_scaling(&asv),
            b's' => sweep(mct),
            key @ (b'8' | b'9') => {
                let l2_flag = key == b'9';
                println!("probe_switch(0, WAIT_FOR_OB_L2FLUSH {}) ...", l2_flag);
                let probe = kfc::probe_switch(0, little, l2_flag);
                println!("probe_switch: {:x?}", probe);
                mct.delay_ms(50);
                print_mailboxes(mct);
                print_state("after probe_switch");
                println!("kfc_test probe done");
            }
            b'e' => {
                energy::run(mct, &asv);
                println!("kfc_test energy done");
            }
            b'a' => {
                for core in 1..4 {
                    if !kfc::is_online(core) {
                        println!("start_core({}): {:?}", core, kfc::start_core(core, little, Route::Pen));
                    }
                }
                mct.delay_ms(50);
                if !kfcfreq::voltage_scaling() {
                    toggle_scaling(&asv);
                }
                sweep(mct);
                println!("kfc_test auto done");
            }
            b'r' => {
                println!("SBOOT's rate and voltage back: {:?}", kfcfreq::disable_voltage_scaling());
                pmu::restart(BootMode::Normal)
            }
            b'd' => {
                println!("SBOOT's rate and voltage back: {:?}", kfcfreq::disable_voltage_scaling());
                pmu::restart(BootMode::Download)
            }
            _ => {}
        }
    }
}

fn toggle_scaling(asv: &Asv) {
    if kfcfreq::voltage_scaling() {
        println!("voltage scaling off: {:?}", kfcfreq::disable_voltage_scaling());
    } else {
        println!("voltage scaling on: {:?}", kfcfreq::enable_voltage_scaling(asv));
    }
    print_vdd();
}

fn print_vdd() {
    match S2mps11::new().buck(BUCK_KFC) {
        Ok(buck) => println!("vdd_kfc {} uV (kfcfreq says {})", buck.microvolts, kfcfreq::kfc_microvolts()),
        Err(error) => println!("vdd_kfc: read failed: {:?}", error),
    }
}

/// Each allowed rate from the slowest up, then down again, back to the rate it started at:
/// the time `set_mhz` took, the registers' rate, `vdd_kfc` read back, and each running core's
/// own measurement after [`HOLD_MS`].
fn sweep(mct: Mct) {
    let start = (kfc::kfc_hz() + 500_000) / 1_000_000;
    let mut rates = [0u32; 2 * kfcfreq::LEVELS.len() + 1];
    let mut count = 0;
    let ceiling = kfcfreq::ceiling_mhz();
    for level in kfcfreq::LEVELS.iter().rev().filter(|level| level.mhz <= ceiling) {
        rates[count] = level.mhz;
        count += 1;
    }
    for level in kfcfreq::allowed().skip(1) {
        rates[count] = level.mhz;
        count += 1;
    }
    rates[count] = start;
    count += 1;
    println!("sweep: ceiling {} MHz, {} steps", kfcfreq::ceiling_mhz(), count);
    for &mhz in &rates[..count] {
        let begin = mct.micros();
        let result = kfcfreq::set_mhz(mhz);
        let took = mct.micros() - begin;
        let vdd = S2mps11::new().buck(BUCK_KFC).map_or(0, |buck| buck.microvolts);
        let before: [u32; 4] = core::array::from_fn(|core| kfc::mailbox(core).read(7));
        mct.delay_ms(HOLD_MS);
        print!(
            "set {:4} MHz: {:?} in {:3} us; kfcclk {:4} MHz, vdd_kfc {:7} uV; cores:",
            mhz,
            result,
            took,
            kfc::kfc_hz() / 1_000_000,
            vdd
        );
        for (core, &first) in before.iter().enumerate() {
            let mailbox = kfc::mailbox(core);
            if mailbox.read(0) != 0 {
                print!(" {}:{} MHz (+{})", core, mailbox.read(6), mailbox.read(7).wrapping_sub(first));
            }
        }
        println!();
    }
    print_vdd();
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
pub(crate) fn little(core: usize) -> ! {
    let mailbox = kfc::mailbox(core);
    mailbox.write(1, cpu::read_midr());
    mailbox.write(2, cpu::read_mpidr());
    mailbox.write(3, cpu::read_clidr());
    mailbox.write(4, cpu::read_ccsidr(0, false));
    mailbox.write(5, cpu::read_ccsidr(1, false));
    mailbox.write(0, 0xA7A7_0000 | core as u32);
    let mct = Mct::new();
    cpu::start_cycle_counter();
    energy::enable_event_stream();
    let mut count: u32 = 0;
    loop {
        if mailbox.take(energy::WORD_MODE) == energy::MODE_IDLE {
            cpu::wfe();
            continue;
        }
        let cycles = cpu::read_cycle_counter();
        let begin = mct.micros();
        energy::spin(energy::SPIN_ITERATIONS);
        let micros = (mct.micros() - begin).max(1) as u32;
        mailbox.write(6, cpu::read_cycle_counter().wrapping_sub(cycles) / micros);
        count = count.wrapping_add(1);
        mailbox.write(7, count);
    }
}
