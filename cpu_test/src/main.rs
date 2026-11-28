//! Reports what the bootloader left: the chip, the core and cluster, the entry mode, the CP15
//! state the secure firmware allows, the caches, the timers, the ATAGS and the PMU's view of
//! the cores. Then turns the MMU and caches on, and measures memory with and without them.
//!
//! Keys afterwards: `r` restart, `d` restart into download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::atags::{Atags, Tag};
use exynos_5410_rs::cpu::{self, CacheGeometry, Mode};
use exynos_5410_rs::drivers::gic::Gic;
use exynos_5410_rs::drivers::gpio::keys;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::{BootArgs, chipid, console, mmu, println, smp, soc};

exynos_5410_rs::entry!(main);

/// A buffer of DRAM for the speed test, well above the image.
const TEST_BUFFER: usize = 0x5000_0000;
const TEST_BYTES: usize = 1 << 20;

fn main(args: BootArgs) -> ! {
    let mct = Mct::new();
    println!("\n=== cpu_test: Exynos 5410 ===");
    report_boot(&args);
    report_chip();
    report_core();
    report_caches();
    mct.start();
    report_timers(mct);
    report_pmu();
    report_atags(args.r2);
    report_misc();

    println!("\n--- memory, MMU and caches off");
    let off = measure(mct);
    mmu::enable();
    println!("--- MMU on: SCTLR {:#010x} ACTLR {:#010x} TTBR0 {:#010x}", cpu::read_sctlr(), cpu::read_actlr(), cpu::read_ttbr0());
    let on = measure(mct);
    if let Some(speedup) = off.checked_div(on) {
        println!("caches speed the writes up {}x", speedup);
    }
    check_uncached_alias();

    println!("\ncpu_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}

fn report_boot(args: &BootArgs) {
    let cpsr = cpu::entry_cpsr();
    println!("entry CPSR {:#010x}: {:?} mode", cpsr, Mode::from_psr(cpsr));
    println!("r0 {:#010x}  r1 (machine) {:#x} ({})  r2 (tags) {:#010x}", args.r0, args.r1, args.r1, args.r2);
    println!("started at {:#010x}", args.load_addr);
}

fn report_chip() {
    let id = chipid::product_id();
    println!("CHIPID {:#010x}: {}, revision {}.{}", id, if chipid::is_exynos5410() { "Exynos 5410" } else { "NOT an Exynos 5410" }, chipid::revision() >> 4, chipid::revision() & 0xF);
}

fn report_core() {
    let (variant, revision) = cpu::revision();
    println!("MIDR {:#010x}: {:?} r{}p{}", cpu::read_midr(), cpu::core_type(), variant, revision);
    println!("MPIDR {:#010x}: cluster {}, core {}", cpu::read_mpidr(), cpu::cluster(), cpu::id());
    let pfr1 = cpu::read_id_pfr1();
    println!("ID_PFR1 {:#010x}: security {}, virtualization {}, generic timer {}", pfr1, (pfr1 >> 4) & 0xF, (pfr1 >> 12) & 0xF, (pfr1 >> 16) & 0xF);
    println!("SCTLR {:#010x}  ACTLR {:#010x} (SMP {})", cpu::read_sctlr(), cpu::read_actlr(), cpu::read_actlr() >> 6 & 1);
    let nsacr = cpu::read_nsacr();
    println!("NSACR {:#010x}: cp10/11 {}, NS_SMP {}  CPACR {:#010x}", nsacr, (nsacr >> 10) & 3, (nsacr >> 18) & 1, cpu::read_cpacr());
    println!("VBAR {:#010x}", cpu::read_vbar());
}

fn report_caches() {
    let clidr = cpu::read_clidr();
    println!("CLIDR {:#010x} (LoC {}, LoUIS {})  CTR {:#010x}, D line {} bytes", clidr, (clidr >> 24) & 7, (clidr >> 21) & 7, cpu::read_ctr(), cpu::dcache_line());
    for level in 0..7 {
        let kind = (clidr >> (level * 3)) & 7;
        if kind == 0 {
            break;
        }
        let describe = |instruction: bool| {
            let geometry = CacheGeometry::from_ccsidr(cpu::read_ccsidr(level, instruction));
            println!("  L{} {}: {} KiB, {} ways, {} sets, {}-byte lines", level + 1, if instruction { "I" } else if kind == 4 { "unified" } else { "D" }, geometry.size() / 1024, geometry.ways, geometry.sets, geometry.line);
        };
        if kind == 1 || kind == 3 {
            describe(true);
        }
        if kind >= 2 {
            describe(false);
        }
    }
}

fn report_timers(mct: Mct) {
    let freq = cpu::read_cntfrq();
    let pct0 = cpu::read_cntpct();
    cpu::start_cycle_counter();
    let mct0 = mct.count();
    let cycles0 = cpu::read_cycle_counter();
    mct.delay_ms(100);
    let cycles = cpu::read_cycle_counter().wrapping_sub(cycles0);
    let mct_counts = mct.count() - mct0;
    let pct = cpu::read_cntpct() - pct0;
    println!("MCT: {} counts in 100 ms (assumed {} Hz)", mct_counts, soc::MCT_CLOCK_HZ);
    println!("CPU clock: ~{} MHz (cycle counter)", cycles / 100_000);
    println!("generic timer: CNTFRQ {} Hz, CNTPCT {} counts in 100 ms", freq, pct);
}

fn report_pmu() {
    let revision = chipid::revision();
    for cluster in 0..2 {
        print_cluster(cluster, revision);
    }
    for n in 0..8 {
        exynos_5410_rs::print!("INFORM{} {:#010x}{}", n, pmu::inform(n), if n % 4 == 3 { "\n" } else { "  " });
    }
    println!("secondary boot address (SYSRAM_NS+0x1C) {:#010x}", smp::boot_address());
}

fn print_cluster(cluster: usize, revision: u8) {
    exynos_5410_rs::print!("PMU cluster {}{}:", cluster, if cluster == cpu::cluster() { " (ours)" } else { "" });
    for core in 0..4 {
        let index = pmu::core_index(cluster, core, revision);
        exynos_5410_rs::print!(" core{}=#{} cfg {:#x} st {:#x};", core, index, pmu::core_power_config(index), pmu::core_power_status(index));
    }
    println!();
}

fn report_atags(address: u32) {
    let Some(tags) = Atags::new(address) else {
        println!("no ATAGS at {:#010x}", address);
        return;
    };
    println!("ATAGS at {:#010x}:", address);
    for tag in tags {
        match tag {
            Tag::Mem { start, size } => println!("  MEM {:#010x}..{:#010x} ({} MiB)", start, start as u64 + size as u64, size >> 20),
            Tag::Cmdline(text) => println!("  CMDLINE {}", text),
            other => println!("  {:?}", other),
        }
    }
}

fn report_misc() {
    let config = console::uart().config();
    println!("UART2: ULCON {:#x} UCON {:#x} UFCON {:#x} UBRDIV {} UFRACVAL {}", config.ulcon, config.ucon, config.ufcon, config.ubrdiv, config.ufracval);
    println!("GIC: {} interrupt lines", Gic::new().lines());
    for (name, pin) in [("power", keys::POWER), ("volume up", keys::VOLUME_UP), ("volume down", keys::VOLUME_DOWN), ("home", keys::HOME)] {
        println!("key {}: function {}, {}", name, pin.function(), if pin.read() { "released" } else { "PRESSED" });
    }
}

/// Microseconds to write and then read back [`TEST_BYTES`] at [`TEST_BUFFER`], as words.
fn measure(mct: Mct) -> u64 {
    let words = TEST_BYTES / 4;
    let begin = mct.micros();
    for i in 0..words {
        // SAFETY: TEST_BUFFER..+TEST_BYTES is DRAM that nothing else uses (far above the image,
        // below the bootloader's framebuffer).
        unsafe { ((TEST_BUFFER + 4 * i) as *mut u32).write_volatile(i as u32) };
    }
    let wrote = mct.micros() - begin;
    let mut bad = 0;
    for i in 0..words {
        // SAFETY: as above.
        if unsafe { ((TEST_BUFFER + 4 * i) as *const u32).read_volatile() } != i as u32 {
            bad += 1;
        }
    }
    let total = mct.micros() - begin;
    println!("1 MiB: write {} us, read {} us, {} bad words", wrote, total - wrote, bad);
    wrote
}

/// After the cached test: the data must reach DRAM through a clean, which the uncached alias
/// then shows.
fn check_uncached_alias() {
    mmu::clean_dcache_range(TEST_BUFFER, TEST_BYTES);
    let alias = mmu::uncached(TEST_BUFFER).expect("TEST_BUFFER is in the alias");
    let words = TEST_BYTES / 4;
    let mut bad = 0;
    for i in 0..words {
        // SAFETY: the uncached alias of the test buffer, mapped by mmu::enable; read only.
        if unsafe { ((alias + 4 * i) as *const u32).read_volatile() } != i as u32 {
            bad += 1;
        }
    }
    println!("uncached alias after clean: {} bad words of {}", bad, words);
}
