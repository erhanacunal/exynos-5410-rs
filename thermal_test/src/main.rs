//! The SoC's temperature and the A15 cluster's clock.
//!
//! At start: the four temperature sensors and the clock registers as SBOOT left them, the ARM
//! supply (BUCK2); then [`Tmu::init`] and the temperatures; then [`cpufreq::init`] and a sweep
//! down every allowed level and back, each measured by the cycle counter.
//!
//! Keys: `t` temperatures and clock, `+` `-` one level up or down, `s` the sweep again, `l` all
//! four cores busy for 20 s with the temperature each second, `g` the governor with trips 2, 4
//! and 6 °C above the temperature now and a hysteresis of 3, under the same load for 30 s and
//! then 20 s with the other cores in `wfe` (core 0 still polls), `r` restart, `d` download
//! mode.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::S2mps11;
use exynos_5410_rs::drivers::tmu::{self, Tmu};
use exynos_5410_rs::thermal::{Governor, Trip};
use exynos_5410_rs::{BootArgs, console, cpu, cpufreq, mmu, print, println, smp};

exynos_5410_rs::entry!(main);

/// Whether the other cores should spin.
static BUSY: AtomicBool = AtomicBool::new(false);
/// Bumped by the other cores' work, so that it is not optimised away.
static SINK: AtomicU32 = AtomicU32::new(0);

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== thermal_test ===");
    mmu::enable();
    cpu::start_cycle_counter();

    println!("--- as SBOOT left it");
    for index in 0..tmu::COUNT {
        let r = Tmu::registers(index);
        println!(
            "TMU{} TRIMINFO {:#010x} CON {:#010x} STATUS {:#x} code {} RISE {:#010x} INTEN {:#x} INTSTAT {:#x}",
            index, r.triminfo, r.control, r.status, r.code, r.rise, r.inten, r.intstat
        );
    }
    print_clock(mct);
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    match pmic.buck(2) {
        Ok(buck) => println!("vdd_arm (BUCK2): {:?}, {} uV, control {:#04x}", buck.mode, buck.microvolts, buck.control),
        Err(error) => println!("vdd_arm (BUCK2): read failed: {:?}", error),
    }

    println!("--- Tmu::init");
    let mut tmu = Tmu::new();
    let busy = tmu.init();
    mct.delay_ms(10);
    println!("not ready: {:#06b}", busy);
    for index in 0..tmu::COUNT {
        let r = Tmu::registers(index);
        println!("TMU{} trim {} CON {:#010x} RISE {:#010x} code {}", index, tmu.trim(index), r.control, r.rise, r.code);
    }
    print_temperatures(&tmu);

    let Some(ceiling) = cpufreq::init() else {
        println!("cpufreq::init: not an A15, or below every level; keys r, d");
        idle();
    };
    println!("--- cpufreq: ceiling {} MHz (SBOOT's rate)", ceiling);
    sweep(mct);

    for core in 1..4 {
        if let Err(error) = smp::start_cpu(core, spinner) {
            println!("core {} not started: {:?}", core, error);
        }
    }

    println!(
        "\nthermal_test done. Keys: t temperatures, + - level, s sweep, l load, g governor, r restart, d download"
    );
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b't' => {
                print_temperatures(&tmu);
                print_clock(mct);
            }
            b'+' => step(mct, true),
            b'-' => step(mct, false),
            b's' => sweep(mct),
            b'l' => load(mct, &tmu, 20),
            b'g' => governor(mct, &tmu),
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}

fn idle() -> ! {
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}

/// The other cores: spin while [`BUSY`], else sleep.
fn spinner(_core: usize) -> ! {
    let mut x: u32 = 1;
    loop {
        while BUSY.load(Ordering::Relaxed) {
            for _ in 0..10_000 {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            }
            SINK.fetch_add(x & 1, Ordering::Relaxed);
        }
        cpu::wfe();
    }
}

/// The cycle counter's rate over 20 ms, in MHz.
fn measured_mhz(mct: Mct) -> u32 {
    let begin = cpu::read_cycle_counter();
    mct.delay_ms(20);
    cpu::read_cycle_counter().wrapping_sub(begin) / 20_000
}

fn print_clock(mct: Mct) {
    let r = cpufreq::registers();
    println!(
        "APLL_CON0 {:#010x} CLK_SRC_CPU {:#010x} CLK_DIV_CPU0 {:#010x} CLK_DIV_CPU1 {:#010x}",
        r.apll_con0, r.clksrc, r.div0, r.div1
    );
    println!("APLL {} Hz, armclk {} Hz; measured {} MHz", cpufreq::apll_hz(), cpufreq::arm_hz(), measured_mhz(mct));
}

fn print_temperatures(tmu: &Tmu) {
    print!("temperatures:");
    for (index, celsius) in tmu.all().into_iter().enumerate() {
        match celsius {
            Some(celsius) => print!(" TMU{} {} C", index, celsius),
            None => print!(" TMU{} -", index),
        }
    }
    println!(", hottest {:?}", tmu.hottest());
}

/// Sets `mhz`, timed, and measures the result.
fn set(mct: Mct, mhz: u32) {
    let begin = mct.micros();
    let result = cpufreq::set_mhz(mhz);
    let took = mct.micros() - begin;
    println!(
        "{:>4} MHz: {:?} in {} us, armclk {} Hz, measured {} MHz, DIV0 {:#010x}",
        mhz,
        result,
        took,
        cpufreq::arm_hz(),
        measured_mhz(mct),
        cpufreq::registers().div0
    );
}

fn sweep(mct: Mct) {
    for level in cpufreq::allowed() {
        set(mct, level.mhz);
    }
    let ceiling = cpufreq::ceiling_mhz();
    for level in cpufreq::LEVELS.iter().rev().skip(1).filter(|level| level.mhz <= ceiling) {
        set(mct, level.mhz);
    }
}

fn step(mct: Mct, up: bool) {
    let now = (cpufreq::arm_hz() + 500_000) / 1_000_000;
    let levels = cpufreq::allowed();
    let next = if up {
        levels.filter(|level| level.mhz > now).last()
    } else {
        cpufreq::allowed().find(|level| level.mhz < now)
    };
    match next {
        Some(level) => set(mct, level.mhz),
        None => println!("{} MHz is the {} allowed", now, if up { "highest" } else { "lowest" }),
    }
}

/// All four cores busy for `seconds`, the temperature and clock printed each second.
fn load(mct: Mct, tmu: &Tmu, seconds: u64) {
    println!("load {} s at {} MHz", seconds, cpufreq::arm_hz() / 1_000_000);
    start_load();
    let begin = mct.micros();
    let mut next = 0;
    while mct.micros() - begin < seconds * 1_000_000 {
        if mct.micros() - begin >= next * 1_000_000 {
            print!("{:>3} s ", next);
            print_temperatures(tmu);
            next += 1;
        }
        busy_work();
    }
    BUSY.store(false, Ordering::Relaxed);
    print_temperatures(tmu);
}

/// Wakes the other cores into [`spinner`]'s work.
fn start_load() {
    BUSY.store(true, Ordering::Relaxed);
    cpu::sev();
}

fn busy_work() {
    let mut x = SINK.load(Ordering::Relaxed);
    for _ in 0..10_000 {
        x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
    }
    SINK.store(x, Ordering::Relaxed);
}

/// The governor with trips just above the temperature now: 30 s of load, then 20 s idle.
fn governor(mct: Mct, tmu: &Tmu) {
    let Some(now) = tmu.hottest() else {
        println!("no temperature");
        return;
    };
    let ceiling = cpufreq::ceiling_mhz();
    let below = |steps: usize| cpufreq::allowed().nth(steps).map_or(200, |level| level.mhz);
    let trips = [
        Trip { celsius: now + 2, max_mhz: below(2) },
        Trip { celsius: now + 4, max_mhz: below(4) },
        Trip { celsius: now + 6, max_mhz: below(6) },
    ];
    println!("governor: {} C now, ceiling {} MHz, trips {:?}, hysteresis 3", now, ceiling, trips);
    let Some(mut governor) = Governor::new(&trips) else {
        println!("Governor::new failed");
        return;
    };
    governor.hysteresis = 3;
    let begin = mct.micros();
    let mut next = 0;
    start_load();
    while mct.micros() - begin < 50_000_000 {
        let elapsed = mct.micros() - begin;
        if elapsed >= 30_000_000 && BUSY.load(Ordering::Relaxed) {
            BUSY.store(false, Ordering::Relaxed);
            println!("{:>5} ms load off", elapsed / 1000);
        }
        if let Some(report) = governor.poll()
            && (report.changed || report.error.is_some())
        {
            println!(
                "{:>5} ms {:?} C trip {:?} -> {} MHz (measured {}) {:?}",
                elapsed / 1000,
                report.celsius,
                report.trip,
                report.mhz,
                measured_mhz(mct),
                report.error
            );
        }
        if elapsed >= next * 1_000_000 {
            println!("{:>3} s {:?} C, {} MHz", next, governor.celsius(), governor.mhz());
            next += 1;
        }
        if BUSY.load(Ordering::Relaxed) {
            busy_work();
        }
    }
    BUSY.store(false, Ordering::Relaxed);
    println!("governor done; back to {} MHz: {:?}", ceiling, cpufreq::set_mhz(ceiling));
}
