//! The heap and Embassy on the Exynos 5410.
//!
//! The heap ([`heap`]): `Vec`, `Box`, `String` and `BTreeMap` on 32 MiB, checked by their
//! contents; how long a small allocation and its free take; a request larger than the heap
//! refused with a null, counted.
//!
//! Embassy ([`embassy`]): how late timers of 1 to 500 ms wake, three timers awaited together,
//! then a job (the primes below a limit, collected in a `Vec`, so the cores allocate at the same
//! time) run three times on core 0 alone and once on each of cores 1-3 at the same time. Cores
//! 1-3 first check their own timers, which wake through core 0's comparator interrupt and
//! `sev`. Afterwards the console is read every 20 ms: `r` restart, `d` download mode, `s` the
//! heap's statistics.

#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::vec::Vec;
use core::alloc::Layout;
use core::fmt::Write;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Instant, Timer};
use exynos_5410_rs::drivers::gic::Gic;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::{BootArgs, console, cpu, embassy, heap, irq, mmu, println, smp, soc};

exynos_5410_rs::entry!(main);
exynos_5410_rs::global_heap!();

const WORKERS: usize = 3;
/// Primes below this, by trial division: the job.
const JOB_LIMIT: u32 = 200_000;
/// Timer rounds each worker checks before taking jobs.
const WORKER_ROUNDS: u32 = 10;
const WORKER_PERIOD_MS: u64 = 50;

/// What cores 1-3 report to core 0.
#[derive(Clone, Copy, Debug)]
enum Report {
    /// Timer rounds done: how late the latest and the average one woke, in µs.
    Timers { core: usize, max_late: u64, mean_late: u64 },
    /// A job done: its result, the sum of the primes found (as a check), and how long it took.
    Job { core: usize, primes: u32, sum: u64, us: u64 },
}

static JOBS: Channel<CriticalSectionRawMutex, u32, WORKERS> = Channel::new();
static REPORTS: Channel<CriticalSectionRawMutex, Report, 8> = Channel::new();

/// The primes below `limit`, in a `Vec` that grows as they are found.
fn primes_below(limit: u32) -> Vec<u32> {
    let mut primes = Vec::new();
    for n in 2..limit {
        if primes.iter().take_while(|&&p| p * p <= n).all(|&p| n % p != 0) {
            primes.push(n);
        }
    }
    primes
}

/// MCT counts as µs.
fn us(counts: u64) -> u64 {
    counts / u64::from(soc::MCT_CLOCK_HZ / 1_000_000)
}

fn verdict(ok: bool) -> &'static str {
    if ok { "OK" } else { "MISMATCH" }
}

fn heap_checks(mct: Mct) {
    let before = heap::stats();

    let begin = mct.count();
    let mut words: Vec<u32> = Vec::new();
    for i in 0..1_000_000u32 {
        words.push(i.wrapping_mul(2_654_435_761));
    }
    let pushed = us(mct.count() - begin);
    let good = words.iter().enumerate().all(|(i, &w)| w == (i as u32).wrapping_mul(2_654_435_761));
    println!("Vec<u32> of 1M pushed one by one in {} us, capacity {}: {}", pushed, words.capacity(), verdict(good));
    drop(words);

    let mut boxed = Box::new([0u8; 64 * 1024]);
    for (i, byte) in boxed.iter_mut().enumerate() {
        *byte = i as u8;
    }
    let good = boxed.iter().enumerate().all(|(i, &b)| b == i as u8);
    println!("Box<[u8; 64 KiB]> at {:#010x}: {}", boxed.as_ptr() as usize, verdict(good));
    drop(boxed);

    let mut text = String::new();
    for i in 0..100 {
        let _ = write!(text, "{},", i);
    }
    println!("String of {} bytes, ends {:?}: {}", text.len(), &text[text.len() - 6..], verdict(text.len() == 290));
    drop(text);

    let mut map = BTreeMap::new();
    for i in 0..1000u32 {
        map.insert(i.wrapping_mul(7919) % 1000, i);
    }
    let good = map.len() == 1000 && map.keys().copied().eq(0..1000);
    println!("BTreeMap of 1000: {}", verdict(good));
    drop(map);

    const SMALL: usize = 10_000;
    let layout = Layout::from_size_align(64, 8).unwrap();
    let begin = mct.count();
    for _ in 0..SMALL {
        // SAFETY: a non-zero size; the block is freed at once with the same layout.
        unsafe {
            let block = alloc::alloc::alloc(layout);
            assert!(!block.is_null());
            alloc::alloc::dealloc(core::hint::black_box(block), layout);
        }
    }
    let ns = us(mct.count() - begin) * 1000 / SMALL as u64;
    println!("{} allocations and frees of 64 bytes: {} ns a pair", SMALL, ns);

    let (_, size) = heap::region();
    let failures = heap::stats().failures;
    let too_large = Layout::from_size_align(size * 2, 8).unwrap();
    // SAFETY: a non-zero size; a block, if one came, would be freed below.
    let block = unsafe { alloc::alloc::alloc(too_large) };
    let refused = block.is_null() && heap::stats().failures == failures + 1;
    if !block.is_null() {
        // SAFETY: allocated just above with this layout.
        unsafe { alloc::alloc::dealloc(block, too_large) };
    }
    println!("{} bytes refused with a null, counted: {}", size * 2, verdict(refused));

    let after = heap::stats();
    println!(
        "Heap: {} bytes used now ({} before), peak {}, {} allocations, {} frees, {} failures: {}",
        after.used,
        before.used,
        after.peak,
        after.allocations,
        after.frees,
        after.failures,
        verdict(after.used == before.used)
    );
}

#[embassy_executor::task(pool_size = 3)]
async fn worker(core: usize) {
    let (mut max_late, mut total_late) = (0, 0);
    for _ in 0..WORKER_ROUNDS {
        let begin = Instant::now();
        Timer::after_millis(WORKER_PERIOD_MS).await;
        let late = begin.elapsed().as_micros() - WORKER_PERIOD_MS * 1000;
        max_late = max_late.max(late);
        total_late += late;
    }
    let mean_late = total_late / u64::from(WORKER_ROUNDS);
    REPORTS.send(Report::Timers { core, max_late, mean_late }).await;
    loop {
        let limit = JOBS.receive().await;
        let begin = Mct::new().count();
        let primes = primes_below(limit);
        let us = us(Mct::new().count() - begin);
        let sum = primes.iter().map(|&p| u64::from(p)).sum();
        REPORTS.send(Report::Job { core, primes: primes.len() as u32, sum, us }).await;
    }
}

/// How late a timer of `ms` wakes, by `embassy-time` and by the MCT directly, in µs.
async fn timer_lateness(ms: u64) -> (u64, u64) {
    let mct = Mct::new();
    let begin = Instant::now();
    let begin_count = mct.count();
    Timer::after_millis(ms).await;
    let by_instant = begin.elapsed().as_micros();
    let by_mct = us(mct.count() - begin_count);
    (by_instant - ms * 1000, by_mct.saturating_sub(ms * 1000))
}

#[embassy_executor::task]
async fn supervisor(spawner: Spawner, workers: usize) {
    println!("Core 0: timer lateness (embassy-time / MCT):");
    for ms in [1, 10, 100, 500] {
        let (instant, mct) = timer_lateness(ms).await;
        println!("  {:>3} ms: {} / {} us late ({})", ms, instant, mct, verdict(instant < 1000));
    }

    let begin = Instant::now();
    join3(Timer::after_millis(100), Timer::after_millis(200), Timer::after_millis(300)).await;
    let together = begin.elapsed().as_millis();
    println!("Timers of 100, 200 and 300 ms together: {} ms ({})", together, verdict((300..=301).contains(&together)));

    for _ in 0..workers {
        match REPORTS.receive().await {
            Report::Timers { core, max_late, mean_late } => println!(
                "Core {}: {} timers of {} ms, late {} us on average, {} us at most ({})",
                core,
                WORKER_ROUNDS,
                WORKER_PERIOD_MS,
                mean_late,
                max_late,
                verdict(max_late < 1000)
            ),
            other => println!("Unexpected report {:?}", other),
        }
    }

    // The job blocks this executor while it runs: nothing else is due now.
    let mct = Mct::new();
    let begin = mct.count();
    let mut expected = (0, 0);
    for _ in 0..WORKERS {
        let primes = primes_below(core::hint::black_box(JOB_LIMIT));
        expected = (primes.len() as u32, primes.iter().map(|&p| u64::from(p)).sum::<u64>());
    }
    let alone = us(mct.count() - begin);
    println!(
        "Core 0 alone: {} jobs (primes below {}: {}, sum {}) in {} ms",
        WORKERS,
        JOB_LIMIT,
        expected.0,
        expected.1,
        alone / 1000
    );

    if workers > 0 {
        let begin = mct.count();
        for _ in 0..WORKERS {
            JOBS.send(JOB_LIMIT).await;
        }
        let mut good = true;
        let mut cores = [false; soc::CPU_COUNT];
        for _ in 0..WORKERS {
            match REPORTS.receive().await {
                Report::Job { core, primes, sum, us } => {
                    println!("  core {}: {} primes, sum {}, in {} ms", core, primes, sum, us / 1000);
                    good &= (primes, sum) == expected;
                    cores[core] = true;
                }
                other => {
                    println!("Unexpected report {:?}", other);
                    good = false;
                }
            }
        }
        let parallel = us(mct.count() - begin);
        let used = cores.iter().filter(|used| **used).count();
        println!(
            "Cores 1-3 together: {} ms on {} cores, {}.{:02}x faster ({})",
            parallel / 1000,
            used,
            alone / parallel.max(1),
            alone * 100 / parallel.max(1) % 100,
            verdict(good && used == WORKERS)
        );
    }

    heap_report();
    println!(
        "Comparator interrupts: {}, unhandled {:?}, spurious {}",
        embassy::alarms(),
        irq::unhandled(),
        irq::spurious()
    );
    println!("async_test done. Keys: r restart, d download mode, s heap statistics");
    spawner.spawn(console_task().unwrap());
}

fn heap_report() {
    let stats = heap::stats();
    println!(
        "Heap: {} of {} bytes used, peak {}, {} allocations, {} frees, {} failures",
        stats.used, stats.size, stats.peak, stats.allocations, stats.frees, stats.failures
    );
}

/// Reads the console every 20 ms.
#[embassy_executor::task]
async fn console_task() {
    let uart = console::uart();
    loop {
        while let Some(byte) = uart.try_read_byte() {
            match byte {
                b'r' => {
                    println!("Restarting");
                    console::flush();
                    pmu::restart(BootMode::Normal);
                }
                b'd' => {
                    println!("Download mode");
                    console::flush();
                    pmu::restart(BootMode::Download);
                }
                b's' => heap_report(),
                _ => {}
            }
        }
        Timer::after_millis(20).await;
    }
}

fn secondary(core: usize) -> ! {
    Gic::new().init_this_cpu();
    embassy::run(|spawner| spawner.spawn(worker(core).unwrap()))
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== async_test ===");
    mmu::enable();
    let (start, length) = heap::region();
    match heap::init() {
        Ok(size) => println!("Heap at {:#010x}, {} bytes reserved, {} usable", start, length, size),
        Err(error) => println!("Heap FAILED: {:?}", error),
    }
    heap_checks(mct);

    irq::init();
    embassy::init();
    irq::enable();

    let mut workers = 0;
    for core in 1..=WORKERS {
        match smp::start_cpu(core, secondary) {
            Ok(()) => workers += 1,
            Err(error) => println!("core {} FAILED to start: {:?}", core, error),
        }
    }
    println!(
        "{} worker cores started, {:?} at {} MHz",
        workers,
        cpu::core_type(),
        exynos_5410_rs::cpufreq::arm_hz() / 1_000_000
    );

    embassy::run(|spawner| spawner.spawn(supervisor(spawner, workers).unwrap()))
}
