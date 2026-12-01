//! What the A7 cluster costs at each rate, with what the phone can measure: no current sensor,
//! but the phone runs from its battery (the UART jig gives no power), so the cell's voltage
//! (MAX17048 `VCELL`, 78.125 µV a bit) sags by the battery's resistance times any extra
//! current. Cores 1-3 alternate between [`spin`] and `wfe` every 3 s, six times at each rate,
//! and the sag is the mean of the idle halves less the busy halves (each sampled over its last
//! 2 s), which cancels the battery's slow drift. The sag is proportional to the A7s' extra
//! power (busy less idle, so not their leakage) with an unknown factor, the same at every rate:
//! the rates compare with each other exactly, not in milliwatts.
//!
//! Then the heat: 20 s idle, 30 s busy, the four TMU sensors averaged over the last 5 s of
//! each. The A15s sit at 200 MHz meanwhile (900 mV with their scaling) so that their own heat
//! and current stay small and constant.

use core::arch::asm;

use exynos_5410_rs::asv::Asv;
use exynos_5410_rs::drivers::max17048::{self, Max17048};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::tmu::{self, Tmu};
use exynos_5410_rs::kfc::{self, Route};
use exynos_5410_rs::{cpu, cpufreq, kfcfreq, print, println};

/// The mailbox word the A15s post the mode in.
pub const WORD_MODE: usize = 8;
/// [`spin`] blocks, measuring the clock.
pub const MODE_BUSY: u32 = 0;
/// `wfe` until the mode changes.
pub const MODE_IDLE: u32 = 1;
/// Iterations of one block: about 4 million cycles, 3 ms at 1200 MHz, 20 ms at 200.
pub const SPIN_ITERATIONS: u32 = 1_000_000;

const CYCLES: usize = 6;
const HALF_MS: u64 = 3000;
const SETTLE_MS: u64 = 1000;
const HEAT_IDLE_MS: u64 = 20_000;
const HEAT_BUSY_MS: u64 = 30_000;
const HEAT_WINDOW_MS: u64 = 5000;
const SAMPLE_MS: u64 = 50;
const A15_MHZ: u32 = 200;
/// The A7 rate and whether its voltage follows the table (else SBOOT's 1.0 V).
const CASES: [(u32, bool); 7] =
    [(200, true), (400, true), (600, false), (600, true), (800, true), (1000, true), (1200, true)];

/// A dependent chain of multiply-adds in registers, `iterations` long: work that touches no
/// memory, which the A7s (data cache off) could only reach uncached.
#[inline(never)]
pub fn spin(iterations: u32) {
    // SAFETY: arithmetic on registers only; the loop ends as `n` reaches 0 (`iterations` > 0).
    unsafe {
        asm!(
            "1:",
            "mla {x}, {x}, {m}, {a}",
            "subs {n}, {n}, #1",
            "bne 1b",
            x = inout(reg) 1u32 => _,
            m = in(reg) 1_664_525u32,
            a = in(reg) 1_013_904_223u32,
            n = inout(reg) iterations.max(1) => _,
            options(nomem, nostack),
        );
    }
}

/// The generic timer's event stream (`CNTKCTL.EVNTEN`, every 2^16 ticks: 2.7 ms at 24 MHz),
/// so that a core in `wfe` looks at its mode again even if the A15s' `sev` does not reach
/// this cluster.
pub fn enable_event_stream() {
    // SAFETY: CNTKCTL only sets PL0 access to the timer and the event stream.
    unsafe {
        asm!(
            "mrc p15, 0, {v}, c14, c1, 0",
            "bic {v}, {v}, #0xFC",
            "orr {v}, {v}, #0xF4",
            "mcr p15, 0, {v}, c14, c1, 0",
            "isb",
            v = out(reg) _,
            options(nomem, nostack, preserves_flags),
        );
    }
}

fn set_mode(mode: u32) {
    for core in 0..4 {
        kfc::mailbox(core).post(WORD_MODE, mode);
    }
    cpu::sev();
}

/// Means over a window, and core 1's blocks in it.
#[derive(Clone, Copy, Default)]
struct Window {
    /// µV.
    uv: i64,
    /// Hundredths of a °C, each sensor.
    centi: [i64; tmu::COUNT],
    /// Core 1's blocks during the window.
    blocks: u32,
}

fn sample(mct: Mct, gauge: Max17048, tmu: &Tmu, ms: u64) -> Window {
    let blocks = kfc::mailbox(1).read(7);
    let (mut uv, mut n) = (0i64, 0i64);
    let mut temps = [(0i64, 0i64); tmu::COUNT];
    let end = mct.micros() + ms * 1000;
    let mut next = mct.micros();
    while mct.micros() < end {
        if let Ok(raw) = gauge.read_word(max17048::REG_VCELL) {
            uv += i64::from(raw) * 625 / 8;
            n += 1;
        }
        for (slot, celsius) in temps.iter_mut().zip(tmu.all()) {
            if let Some(celsius) = celsius {
                slot.0 += i64::from(celsius);
                slot.1 += 1;
            }
        }
        next += SAMPLE_MS * 1000;
        while mct.micros() < next {}
    }
    Window {
        uv: uv / n.max(1),
        centi: temps.map(|(sum, n)| sum * 100 / n.max(1)),
        blocks: kfc::mailbox(1).read(7).wrapping_sub(blocks),
    }
}

/// What one case gave.
#[derive(Clone, Copy, Default)]
struct Case {
    mhz: u32,
    uv: u32,
    sag: [i64; CYCLES],
    idle_blocks: u32,
    busy_blocks: u32,
    heat_idle: Window,
    heat_busy: Window,
    measured: [u32; 3],
    crate_idle: i32,
    crate_busy: i32,
}

impl Case {
    fn mean_sag(&self) -> i64 {
        self.sag.iter().sum::<i64>() / CYCLES as i64
    }
}

/// `value` thousandths as `x.yy`.
fn milli(value: i64) -> (&'static str, i64, i64) {
    let sign = if value < 0 { "-" } else { "" };
    let value = value.abs();
    (sign, value / 1000, value % 1000 / 10)
}

fn crate_now(gauge: Max17048) -> i32 {
    gauge.read_word(max17048::REG_CRATE).map_or(0, |raw| i32::from(raw as i16) * 208)
}

/// Runs every case and prints each as it ends, then a table.
pub fn run(mct: Mct, asv: &Asv) {
    for core in 1..4 {
        if !kfc::is_online(core) {
            println!("start_core({}): {:?}", core, kfc::start_core(core, crate::little, Route::Pen));
        }
    }
    let a15_ceiling = cpufreq::init();
    println!(
        "A15: ceiling {:?}, scaling {:?}, {} MHz: {:?}",
        a15_ceiling,
        cpufreq::enable_voltage_scaling(asv).map(|scaling| scaling.now_uv),
        A15_MHZ,
        cpufreq::set_mhz(A15_MHZ)
    );
    let gauge = Max17048::new();
    gauge.init();
    let mut tmu = Tmu::new();
    tmu.init();
    let mut results = [Case::default(); CASES.len()];

    for (result, &(mhz, scaling)) in results.iter_mut().zip(&CASES) {
        if scaling && !kfcfreq::voltage_scaling() {
            if let Err(error) = kfcfreq::enable_voltage_scaling(asv) {
                println!("enable_voltage_scaling: {:?}", error);
            }
        } else if !scaling && kfcfreq::voltage_scaling() {
            println!("SBOOT's voltage: {:?}", kfcfreq::disable_voltage_scaling());
        }
        if let Err(error) = kfcfreq::set_mhz(mhz) {
            println!("set_mhz({}): {:?}; skipped", mhz, error);
            continue;
        }
        result.mhz = mhz;
        result.uv = kfcfreq::kfc_microvolts();
        for sag in result.sag.iter_mut() {
            set_mode(MODE_IDLE);
            mct.delay_ms(SETTLE_MS);
            let idle = sample(mct, gauge, &tmu, HALF_MS - SETTLE_MS);
            set_mode(MODE_BUSY);
            mct.delay_ms(SETTLE_MS);
            let busy = sample(mct, gauge, &tmu, HALF_MS - SETTLE_MS);
            *sag = idle.uv - busy.uv;
            result.idle_blocks += idle.blocks;
            result.busy_blocks += busy.blocks;
        }
        set_mode(MODE_IDLE);
        mct.delay_ms(HEAT_IDLE_MS - HEAT_WINDOW_MS);
        result.heat_idle = sample(mct, gauge, &tmu, HEAT_WINDOW_MS);
        result.crate_idle = crate_now(gauge);
        set_mode(MODE_BUSY);
        mct.delay_ms(HEAT_BUSY_MS - HEAT_WINDOW_MS);
        result.heat_busy = sample(mct, gauge, &tmu, HEAT_WINDOW_MS);
        result.crate_busy = crate_now(gauge);
        result.measured = core::array::from_fn(|index| kfc::mailbox(index + 1).read(6));
        print_result(result);
    }

    set_mode(MODE_BUSY);
    if !kfcfreq::voltage_scaling() {
        let _ = kfcfreq::enable_voltage_scaling(asv);
    }
    println!("A7 back to 600 MHz: {:?}", kfcfreq::set_mhz(600));
    if let Some(ceiling) = a15_ceiling {
        println!(
            "A15 back to {} MHz: {:?}, SBOOT's voltage: {:?}",
            ceiling,
            cpufreq::set_mhz(ceiling),
            cpufreq::disable_voltage_scaling()
        );
    }

    println!(
        "summary: rate, vdd_kfc, sag mV, sag per GHz mV, sag per GHz relative to 600 MHz at 1.0 V, hottest rise C"
    );
    let reference = results.iter().find(|result| result.mhz == 600 && result.uv == 1_000_000).copied();
    for result in results.iter().filter(|result| result.mhz != 0) {
        let per_ghz = result.mean_sag() * 1000 / i64::from(result.mhz);
        let (s, a, b) = milli(result.mean_sag());
        let (s2, c, d) = milli(per_ghz);
        let relative = reference
            .map_or(0, |reference| per_ghz * 100 / (reference.mean_sag() * 1000 / i64::from(reference.mhz)).max(1));
        let rise = (0..tmu::COUNT)
            .map(|index| result.heat_busy.centi[index] - result.heat_idle.centi[index])
            .max()
            .unwrap_or(0);
        let (s3, e, f) = milli(rise * 10);
        println!(
            "  {:4} MHz {:4} mV: {}{}.{:02} mV, {}{}.{:02} mV/GHz, {:3} %, {}{}.{:02} C",
            result.mhz,
            result.uv / 1000,
            s,
            a,
            b,
            s2,
            c,
            d,
            relative,
            s3,
            e,
            f
        );
    }
}

fn print_result(result: &Case) {
    let (s, a, b) = milli(result.mean_sag());
    let min = result.sag.iter().min().copied().unwrap_or(0);
    let max = result.sag.iter().max().copied().unwrap_or(0);
    let (s1, c, d) = milli(min);
    let (s2, e, f) = milli(max);
    print!(
        "A7 {:4} MHz at {:4} mV: sag {}{}.{:02} mV ({}{}.{:02} to {}{}.{:02}); blocks idle {} busy {}; heat:",
        result.mhz,
        result.uv / 1000,
        s,
        a,
        b,
        s1,
        c,
        d,
        s2,
        e,
        f,
        result.idle_blocks,
        result.busy_blocks
    );
    for index in 0..tmu::COUNT {
        let idle = result.heat_idle.centi[index];
        let busy = result.heat_busy.centi[index];
        print!(" {}.{:02}->{}.{:02}", idle / 100, idle % 100, busy / 100, busy % 100);
    }
    let (s3, g, h) = milli(result.heat_idle.uv - result.heat_busy.uv);
    println!(
        " C; long sag {}{}.{:02} mV; CRATE {} -> {} m%/h; cores {:?} MHz",
        s3, g, h, result.crate_idle, result.crate_busy, result.measured
    );
}
