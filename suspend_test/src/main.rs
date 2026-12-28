//! Suspend to RAM ([`suspend`]) on the phone: the chip sleeps, DRAM in self-refresh, and comes
//! back through the secure firmware to where it left.
//!
//! 1. The display goes off with its supplies, the WiFi chip is held in reset.
//! 2. Two wake-up sources: the PMIC's RTC alarm, [`ALARM_S`] seconds ahead (its interrupt line,
//!    EINT7, with only `RTCA0` unmasked at the PMIC), and the power key (EINT18).
//! 3. What it has printed so far goes to the pstore, with "asleep": if the chip never comes
//!    back but restarts, the next firmware tells that much.
//! 4. [`suspend::enter`]; then, awake: HS-I2C1 set up again, the PMIC's interrupts read (which
//!    source woke it) and its masks put back, the alarm off, the clock read again (how long the
//!    chip slept, in seconds, against the MCT's count), and the [`suspend::Report`]: what each
//!    block looked like on waking.
//! 5. [`ROUNDS`] times, each deeper than the last ([`DEPTHS`]), then the report into the pstore and a restart: uart_boot boots the
//!    saved firmware, which logs it (`GET /api/log`). With [`SAVE`], each time the pstore is
//!    written the report goes to USERDATA too (`storage`, `xxl/pstore.txt`, the firmware's
//!    `GET /api/pstore`): a restart by the keys loses DRAM.
//!
//! Sent over WiFi: `POST /api/restart` to the firmware, then
//! `tools/httpboot.py --host PHONE --wait 40 suspend_test.bin`. If neither the alarm nor the
//! power key brings it back, only taking the battery out does.

#![no_std]
#![no_main]

extern crate alloc;

mod storage;

use core::fmt::{self, Write};
use core::sync::atomic::{AtomicBool, Ordering};

use exynos_5410_rs::drivers::bcm4335;
use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::eint::{Eint, Trigger};
use exynos_5410_rs::drivers::gic::Gic;
use exynos_5410_rs::drivers::gpio::{Bank, Pull, keys};
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::max17048::{self, Max17048};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::rtc::Rtc;
use exynos_5410_rs::drivers::s2mps11::{self, INT2_RTCA0, REG_INT1, REG_INT1M, S2mps11};
use exynos_5410_rs::drivers::wdt;
use exynos_5410_rs::smp::SpinLock;
use exynos_5410_rs::suspend::{self, Diffs, Wake};
use exynos_5410_rs::time::DateTime;
use exynos_5410_rs::{BootArgs, chipid, console, cpu, cpufreq, mmu, println, pstore, smp, soc};

exynos_5410_rs::entry!(main);

/// The alarm wakes the chip this many seconds after it goes to sleep.
const ALARM_S: i64 = 180;
/// The wake-up alone: the bootloader boots on waking instead of resuming here
/// ([`Wake::restart`]).
const RESTART: bool = false;
/// Only the non-secure SYSRAM page (the bootloader's code and words there) printed, then a
/// restart: no sleep.
const DUMP_ONLY: bool = false;
/// CPU1 started to watch the sleep ([`watcher`]). The secure monitor closes DRAM on its way to
/// the sleep's `wfi`, so a core still running from DRAM may keep the cluster from going down.
const WATCH: bool = false;
/// The watchdog, armed just before the sleep, shorter than the wake-up sources: a chip that
/// really sleeps stops it, one that hangs on the way to the sleep is reset by it. 0: not armed.
const WDT_MS: u32 = 0;
/// The watchdog outside the sleep: a hang on the way there restarts the phone too.
const WDT_SETUP_MS: u32 = 25_000;
/// The report to USERDATA too, not only to the pstore. Off: it hung the test here before the
/// sleep (2026-12-28, after the move to ext4_rs 3.0), and the console has everything.
const SAVE: bool = false;
/// The eMMC's supply cut before the sleep ([`emmc_off`]), as Linux does.
const EMMC_OFF: bool = false;
/// The SoC RTC's tick already pending as the chip goes to sleep, at the PMU and at the GIC: the
/// sequencer must give the sleep up, the monitor's `wfi` fall through and the SMC return. If it
/// does, the way to the `wfi` works; if the watchdog resets the chip, it hung before it.
const EARLY: bool = false;
/// `EXYNOS5_IRQ_RTC_TIC`: SPI 44.
const RTC_TIC_IRQ: u16 = 32 + 44;
/// The `SYS_AFTR` column of `exynos5410_pmu_config` where it differs from `SYS_SLEEP`: only the cores off.
#[allow(dead_code)]
const AFTR: &[(u16, u8)] = &[
    (0x1094, 1),
    (0x1098, 1),
    (0x1100, 1),
    (0x1104, 1),
    (0x110C, 1),
    (0x1120, 1),
    (0x1124, 1),
    (0x112C, 1),
    (0x1140, 1),
    (0x1144, 1),
    (0x1148, 1),
    (0x114C, 1),
    (0x1150, 1),
    (0x1154, 1),
    (0x1158, 1),
    (0x115C, 1),
    (0x1160, 1),
    (0x1164, 1),
    (0x1170, 1),
    (0x1180, 3),
    (0x1188, 3),
    (0x1190, 3),
    (0x1198, 3),
    (0x11A0, 1),
    (0x11B0, 1),
    (0x1200, 1),
    (0x1204, 1),
    (0x1210, 1),
    (0x1214, 1),
    (0x1218, 1),
    (0x121C, 1),
    (0x1220, 1),
    (0x1224, 1),
    (0x1228, 1),
    (0x122C, 1),
    (0x1230, 1),
    (0x1234, 1),
    (0x1240, 1),
    (0x1250, 1),
    (0x1260, 1),
    (0x1280, 1),
    (0x1284, 1),
    (0x12C0, 1),
    (0x1300, 1),
    (0x1320, 1),
    (0x1340, 1),
    (0x1344, 1),
    (0x1348, 1),
    (0x1400, 7),
    (0x1404, 7),
    (0x1408, 7),
    (0x140C, 7),
    (0x1410, 7),
    (0x1414, 7),
    (0x1418, 7),
    (0x1480, 1),
    (0x1484, 1),
    (0x1488, 1),
    (0x148C, 1),
    (0x1490, 1),
    (0x1494, 1),
    (0x1498, 1),
    (0x14C0, 1),
    (0x14C8, 1),
    (0x14CC, 1),
    (0x14D0, 1),
    (0x14D4, 1),
    (0x14D8, 1),
    (0x1580, 1),
    (0x1588, 1),
    (0x158C, 1),
    (0x1590, 1),
    (0x1594, 1),
    (0x1598, 1),
];
/// The `SYS_LPA` column where it differs: TOP kept, the pads and most clocks down.
const LPA: &[(u16, u8)] = &[
    (0x110C, 1),
    (0x112C, 1),
    (0x1130, 0),
    (0x1138, 0),
    (0x114C, 1),
    (0x1188, 3),
    (0x1194, 0),
    (0x11A0, 1),
    (0x11A4, 0),
    (0x11B0, 1),
    (0x11B4, 0),
    (0x11E4, 0),
    (0x1204, 1),
    (0x1240, 1),
    (0x1280, 1),
    (0x1284, 1),
    (0x12C0, 1),
    (0x1320, 1),
    (0x1340, 1),
    (0x1344, 1),
    (0x1418, 7),
    (0x1498, 1),
    (0x14D8, 1),
    (0x1598, 1),
];
/// The sleep with the supplies kept: `XUSBXTI`, `XXTI`, `EXT_REGULATOR` (the PMIC's `PWREN`).
#[allow(dead_code)]
const SUPPLIES_ON: &[(u16, u8)] = &[(0x1280, 1), (0x1284, 1), (0x12C0, 1)];
/// The kernel's idle way down for each ([`Wake::idle`]), or its suspend's.
const IDLE: bool = true;
/// One sleep each: its name, the registers over the `SYS_SLEEP` column, and whether the SoC
/// RTC's tick wakes it (else only the PMIC's alarm, an EINT, or the power key). `AFTR`, `LPA`
/// and `SUPPLIES_ON` or none (`&[]`) for the depth.
const DEPTHS: [(&str, &[(u16, u8)], bool); 1] = [("LPA, power key or alarm", LPA, false)];
/// The battery's sag in LPA, in standby's `wfi` and busy compared ([`compare_sag`]), instead of
/// the sleeps.
const SAG: bool = false;
/// How long each state lasts, and how many times the four of them run.
const SAG_S: u32 = 5;
const SAG_CYCLES: usize = 7;
/// Sleeps in a row.
const ROUNDS: u32 = DEPTHS.len() as u32;

/// Everything printed, for the pstore.
struct Log {
    text: [u8; pstore::CAPACITY],
    len: usize,
}

impl Write for Log {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let n = text.len().min(self.text.len() - self.len);
        self.text[self.len..self.len + n].copy_from_slice(&text.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

static LOG: SpinLock<Log> = SpinLock::new(Log { text: [0; pstore::CAPACITY], len: 0 });

/// `println!`, and the line kept for the pstore.
macro_rules! say {
    ($($arg:tt)*) => {{
        println!($($arg)*);
        let mut log = LOG.lock();
        let _ = writeln!(log, $($arg)*);
    }};
}

/// What was printed, and `extra` after it (not kept in the log), into the pstore.
fn keep_log(extra: &str) {
    let mut log = LOG.lock();
    let len = log.len;
    let _ = log.write_str(extra);
    pstore::write(&log.text[..log.len]);
    if SAVE {
        if let Err(error) = storage::save(&log.text[..log.len]) {
            println!("USERDATA: report not saved: {:?}", error);
        }
    }
    log.len = len;
}

/// Set just before the sleep: CPU1 watches the PMU for [`WATCH_MS`], then waits for interrupts
/// (masked) like a core taken offline, so the sleep can take the cluster down.
static ARMED: AtomicBool = AtomicBool::new(false);
const WATCH_MS: u64 = 3000;

/// CPU1: what the PMU's sequencer does while CPU0 goes to sleep, every 200 ms. If its lines
/// stop before it says it is done, the chip slept under it.
fn watcher(_core: usize) -> ! {
    let mct = Mct::new();
    while !ARMED.load(Ordering::Acquire) {
        core::hint::spin_loop();
    }
    let start = mct.micros();
    while mct.micros() - start < WATCH_MS * 1000 {
        let pmu = |offset: usize| register(soc::PMU_BASE + offset);
        println!(
            "[cpu1 {} ms] seq cfg {:#x} status {:#x} option {:#x}, CPU0 {:#x} CPU1 {:#x}, L2 {:#x}, WAKEUP_STAT {:#x}",
            (mct.micros() - start) / 1000,
            pmu(0x200),
            pmu(0x204),
            pmu(0x208),
            pmu(0x2004),
            pmu(0x2084),
            pmu(0x2604),
            pmu(0x600)
        );
        mct.delay_ms(200);
    }
    println!("[cpu1] done watching: to wfi");
    cpu::halt()
}

/// The chip's own RTC (`EXYNOS5_PA_RTC`): its tick, a wake-up source the PMU takes without
/// EINTs (`WAKEUP_MASK` bit 2), counts the 32 768 Hz clock the PMIC gives it.
const SOC_RTC: usize = 0x101E_0000;
const RTC_INTP: usize = SOC_RTC + 0x30;
const RTC_CON: usize = SOC_RTC + 0x40;
const RTC_TICCNT: usize = SOC_RTC + 0x44;
const RTC_CURTICCNT: usize = SOC_RTC + 0x90;
/// `RTCCON`: `CTLEN` (registers writable), `TICKSEL` (bits 7:4, 0: 32 768 Hz), `TICEN`.
const RTC_CTLEN: u32 = 1 << 0;
const RTC_TICKSEL: u32 = 0xF << 4;
const RTC_TICEN: u32 = 1 << 8;
/// The tick wakes the chip after this long, before the PMIC's alarm.
const TICK_S: u32 = 3;

fn write_register(address: usize, value: u32) {
    // SAFETY: a register of the chip's, written.
    unsafe { (address as *mut u32).write_volatile(value) }
}

/// The SoC RTC's tick after `seconds` (0: off), its pending bits cleared.
fn soc_tick(seconds: u32) {
    let con = register(RTC_CON) & !(RTC_TICKSEL | RTC_TICEN);
    write_register(RTC_CON, con | RTC_CTLEN);
    write_register(RTC_INTP, 0b11);
    if seconds > 0 {
        write_register(RTC_TICCNT, seconds * 32_768);
        write_register(RTC_CON, con | RTC_CTLEN | RTC_TICEN);
    }
    write_register(RTC_CON, register(RTC_CON) & !RTC_CTLEN);
}

/// The local power domains (`EXYNOS5_*_CONFIGURATION`, status 4 above): Linux has them off
/// (their devices suspended) before it sleeps.
const DOMAINS: [(&str, usize); 7] = [
    ("GSCL", 0x4000),
    ("ISP", 0x4020),
    ("MFC", 0x4060),
    ("G3D", 0x4080),
    ("DISP0", 0x40A0),
    ("DISP1", 0x40C0),
    ("MAU", 0x40E0),
];

/// Each domain's status, and those on turned off (`exynos_pd_power` off: 0, then its status
/// waited for, 10 ms at most).
fn domains_off(mct: Mct) {
    for (name, offset) in DOMAINS {
        let conf = soc::PMU_BASE + offset;
        let before = register(conf + 4);
        if before & 0x7 == 0 {
            say!("  domain {}: off ({:#x})", name, before);
            continue;
        }
        write_register(conf, 0);
        let start = mct.micros();
        while register(conf + 4) & 0x7 != 0 && mct.micros() - start < 10_000 {}
        say!("  domain {}: on ({:#x}), turned off: {:#x}", name, before, register(conf + 4));
    }
}

/// A register's word.
fn register(address: usize) -> u32 {
    // SAFETY: a register of the chip's, read.
    unsafe { (address as *const u32).read_volatile() }
}

/// The eMMC off as `dw_mci_suspend` leaves it (`exynos_dwmci0_cfg_gpio(0)`): `eMMC_EN`
/// (`GPC0(2)`) low, the clock, command and data pins inputs, then 50 ms. A card left powered
/// stays in the transfer state on an 8-bit DDR bus, where the boot ROM may not be able to read
/// the first bootloader stage from it on waking. The card is not usable after this.
fn emmc_off(mct: Mct) {
    let gpc0 = Bank::at(soc::GPIO_RT_BASE + 0xE0);
    let gpc3 = Bank::at(soc::GPIO_RT_BASE + 0x100);
    gpc0.pin(2).set_output(false);
    for pin in [0, 1, 3, 4, 5, 6] {
        gpc0.pin(pin).set_input(Pull::None);
    }
    for pin in 0..4 {
        gpc3.pin(pin).set_input(Pull::None);
    }
    mct.delay_ms(50);
    println!(
        "  eMMC off: GPC0 CON {:#x} DAT {:#x}, GPC3 CON {:#x}",
        register(gpc0.base()),
        gpc0.levels(),
        register(gpc3.base())
    );
}

fn clock(rtc: &Rtc, mct: Mct) -> Option<DateTime> {
    rtc.read(mct).ok().and_then(|reading| reading.time())
}

fn show_diffs(name: &str, diffs: &Diffs) {
    say!("  {}: {} of {} differed on waking", name, diffs.count, diffs.compared);
    for &(address, before, after) in diffs.kept() {
        say!("    {:#010x}: {:#010x} -> {:#010x}", address, before, after);
    }
}

/// One sleep, woken by the alarm or the power key. Returns whether the chip came back from
/// a sleep.
fn round(n: u32, mct: Mct, pmic: &S2mps11, rtc: &Rtc) -> bool {
    let power = Eint::of(keys::POWER);
    let pmic_irq = Eint::of(s2mps11::IRQ_PIN);

    // The PMIC: only the alarm interrupts, what was pending read away.
    let mut masks = [0u8; 3];
    if let Err(error) = pmic.read_many(REG_INT1M, &mut masks) {
        say!("round {}: PMIC masks not read: {:?}", n, error);
        return false;
    }
    let mut pending = [0u8; 3];
    let _ = pmic.read_many(REG_INT1, &mut pending);
    let _ = pmic.write(REG_INT1M, 0xFF);
    let _ = pmic.write(REG_INT1M + 1, !INT2_RTCA0);
    let _ = pmic.write(REG_INT1M + 2, 0xFF);
    let _ = pmic.read_many(REG_INT1, &mut [0u8; 3]);

    // The alarm first awake: does its line fall a couple of seconds after it is set?
    if let Some(now) = clock(rtc, mct) {
        let set = rtc.set_alarm(mct, now.add_seconds(2));
        let start = mct.micros();
        let mut fell = None;
        while mct.micros() - start < 4_000_000 {
            if !s2mps11::IRQ_PIN.read() {
                fell = Some((mct.micros() - start) / 1000);
                break;
            }
        }
        let mut seen = [0u8; 3];
        let _ = pmic.read_many(REG_INT1, &mut seen);
        let _ = rtc.stop_alarm(mct);
        // The alarm matches for its whole second: pending again after the read above.
        mct.delay_ms(1100);
        let _ = pmic.read_many(REG_INT1, &mut [0u8; 3]);
        say!(
            "round {}: alarm check ({:?}): its line fell after {:?} ms, PMIC INT1-3 {:02x?}, line now {}",
            n,
            set,
            fell,
            seen,
            s2mps11::IRQ_PIN.read()
        );
    }

    let Some(now) = clock(rtc, mct) else {
        say!("round {}: the clock was not read", n);
        return false;
    };
    let at = now.add_seconds(ALARM_S);
    let alarm_set = rtc.set_alarm(mct, at);
    say!(
        "\nround {}: {} UTC, alarm at {} ({:?}), PMIC masks {:02x?}, were pending {:02x?}",
        n,
        now,
        at,
        alarm_set,
        masks,
        pending
    );

    // The PMIC's line must be high (nothing pending) for the alarm's fall to be an edge.
    let mut cleared = [0u8; 3];
    let _ = pmic.read_many(REG_INT1, &mut cleared);
    if !s2mps11::IRQ_PIN.read() {
        say!("round {}: the PMIC's line stays low (pending {:02x?}): the alarm cannot wake it", n, cleared);
    }
    power.configure(Trigger::FallingEdge, Pull::None);
    pmic_irq.configure(Trigger::FallingEdge, Pull::None);
    while !keys::POWER.read() {
        mct.delay_ms(10);
    }
    power.clear();
    pmic_irq.clear();
    power.unmask();
    pmic_irq.unmask();

    say!(
        "  before: alarm {:02x?}, lines: PMIC {} power {}, cores {:x?}, PS_HOLD_CONTROL {:#x}",
        rtc.alarm(),
        s2mps11::IRQ_PIN.read(),
        keys::POWER.read(),
        core::array::from_fn::<u32, 8, _>(|core| register(soc::PMU_BASE + 0x2004 + 0x80 * core)),
        register(soc::PMU_BASE + 0x330C)
    );
    // The PMIC's rails and how each is enabled (bits 7:6 of its control: 3 on, 2 low power,
    // 1 on while PWREN is high (off in the sleep, `SEC_OPMODE_STANDBY`), 0 off).
    let mut rails = [0u8; 0x63 - 0x25];
    match pmic.read_many(0x25, &mut rails) {
        Ok(()) => {
            let mode = |at: u8| rails[(at - 0x25) as usize] >> 6;
            let bucks = [0x25, 0x27, 0x29, 0x2B, 0x2D, 0x33, 0x35, 0x37, 0x39, 0x3B].map(mode);
            let ldos: [u8; 38] = core::array::from_fn(|n| mode(0x3D + n as u8));
            say!("  PMIC: CTRL1 {:?}, bucks 1-10 {:?}", pmic.read(0x0C), bucks);
            say!("  PMIC: LDOs 1-38 {:?}", ldos);
        }
        Err(error) => say!("  PMIC rails not read: {:?}", error),
    }
    // What the bootloader keeps in the non-secure SYSRAM page (INFORM0/1 at 0x8/0xC, the
    // cores' state words from 0x28, the GIC's from 0x38).
    let sysram: [u32; 24] = core::array::from_fn(|n| register(0x0207_3000 + 4 * n));
    say!("  SYSRAM NS 0x00-0x5c: {:08x?}", sysram);
    // The SoC RTC's tick: does its count move (the 32 kHz clock there)?
    let ticks = DEPTHS[n as usize - 1].2;
    soc_tick(if ticks { TICK_S } else { 0 });
    let count = register(RTC_CURTICCNT);
    mct.delay_ms(100);
    say!(
        "  SoC RTC tick in {} s: RTCCON {:#x}, count {} -> {} in 100 ms, INTP {:#x}",
        TICK_S,
        register(RTC_CON),
        count,
        register(RTC_CURTICCNT),
        register(RTC_INTP)
    );
    let arm_before = cpufreq::arm_hz();
    say!(
        "asleep: wakes in {} s (the SoC's tick), {} s (the PMIC's alarm), or on the power key{}",
        TICK_S,
        ALARM_S,
        if RESTART { "; and boots then (INFORM1 left clear): S-Boot's banner means the chip woke" } else { "" }
    );
    println!("  depth: {}, idle way {}", DEPTHS[n as usize - 1].0, IDLE);
    println!("  keeping the report");
    console::flush();
    keep_log("asleep, the report ends here: the chip did not come back\n");
    println!("  report kept; CPU1 watching {}, watchdog {} ms; to the sleep", WATCH, WDT_MS);
    console::flush();
    if EMMC_OFF {
        emmc_off(mct);
        console::flush();
    }
    if EARLY {
        let gic = Gic::new();
        gic.init();
        gic.enable(RTC_TIC_IRQ);
        soc_tick(1);
        mct.delay_ms(1200);
        println!(
            "  early: tick INTP {:#x}, GIC highest pending {} (expected {}), WAKEUP_STAT {:#x}",
            register(RTC_INTP),
            gic.highest_pending_raw(),
            RTC_TIC_IRQ,
            register(soc::PMU_BASE + 0x600)
        );
        console::flush();
    }
    ARMED.store(true, Ordering::Release);
    if WDT_MS > 0 {
        wdt::start(WDT_MS);
    } else {
        wdt::stop();
    }
    let start = mct.count();
    let result = suspend::enter(
        mct,
        Wake {
            eints: (1 << power.number()) | (1 << pmic_irq.number()),
            soc_rtc: ticks,
            restart: RESTART,
            overrides: DEPTHS[n as usize - 1].1,
            idle: IDLE,
        },
    );
    wdt::start(WDT_SETUP_MS);
    let tick_pending = register(RTC_INTP);
    if EARLY {
        Gic::new().disable(RTC_TIC_IRQ);
    }
    soc_tick(0);

    // Awake: the PMIC's bus first.
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let mut woke_by = [0u8; 3];
    let int_read = pmic.read_many(REG_INT1, &mut woke_by);
    let after = clock(rtc, mct);
    let stopped = rtc.stop_alarm(mct);
    for (index, &mask) in masks.iter().enumerate() {
        let _ = pmic.write(REG_INT1M + index as u8, mask);
    }
    let power_pending = power.is_pending();
    let pmic_pending = pmic_irq.is_pending();
    power.mask();
    pmic_irq.mask();
    power.clear();
    pmic_irq.clear();

    let report = match result {
        Ok(report) => report,
        Err(error) => {
            say!("not asleep: {:?}", error);
            return false;
        }
    };
    let slept_s = after.map(|after| after.to_unix() - now.to_unix());
    let mct_us = mct.count().wrapping_sub(start) / (soc::MCT_CLOCK_HZ as u64 / 1_000_000);
    say!(
        "awake: resumed {}, early wakeup {}, SMC returned {:?}",
        report.resumed,
        report.early_wakeup,
        report.smc_answer
    );
    say!(
        "  clock {:?} UTC: {:?} s since the alarm was set; MCT {} -> {} (running {}), {} us by it",
        after,
        slept_s,
        report.mct_before,
        report.mct_after,
        report.mct_running,
        mct_us
    );
    say!(
        "  WAKEUP_STAT {:#x}, EINT pending {:08x?}, PMIC INT1-3 {:02x?} ({:?}), EINT7 {} EINT18 {}",
        report.wakeup_stat,
        report.eint_pending,
        woke_by,
        int_read,
        pmic_pending,
        power_pending
    );
    say!("  SoC RTC INTP {:#x} (bit 0: the tick)", tick_pending);
    say!(
        "  RST_STAT {:#x} -> {:#x}, cores {:x?}, alarm off {:?}",
        report.rst_stat.0,
        report.rst_stat.1,
        report.cores,
        stopped
    );
    say!("  A15 {} MHz before, {} MHz after", arm_before / 1_000_000, cpufreq::arm_hz() / 1_000_000);
    show_diffs("clocks", &report.clocks);
    show_diffs("PLLs", &report.plls);
    show_diffs("GPIO", &report.gpio);
    show_diffs("UART", &report.uart);
    show_diffs("GIC", &report.gic);
    show_diffs("combiner", &report.combiner);
    show_diffs("PMU", &report.pmu);
    report.resumed
}

/// What core 0 does for [`SAG_S`], ended by the SoC RTC's tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Nap {
    /// `wfi`, as `standby` waits.
    Wfi,
    /// LPA ([`Wake::idle`]).
    Lpa,
    /// A loop, for the scale.
    Busy,
}

/// The cell's voltage (MAX17048 `VCELL`, 78.125 µV a bit) at the end of each state, the A15 at
/// 200 MHz, everything else off, in the order `wfi`, LPA, `wfi`, busy: each LPA and each busy
/// is set against the `wfi`s on both sides of it, so the battery's drift cancels out.
fn compare_sag(mct: Mct) {
    const ORDER: [Nap; 4] = [Nap::Wfi, Nap::Lpa, Nap::Wfi, Nap::Busy];
    say!(
        "cpufreq: ceiling {:?} MHz, 200 MHz: {:?}, now {} Hz",
        cpufreq::init(),
        cpufreq::set_mhz(200),
        cpufreq::arm_hz()
    );
    let gauge = Max17048::new();
    gauge.init();
    cpu::mask_irq();
    let gic = Gic::new();
    gic.init();
    gic.enable(RTC_TIC_IRQ);
    say!("gauge before: {:?}", gauge.read());
    for n in 0..4 * SAG_CYCLES + 1 {
        let nap = ORDER[n % 4];
        wdt::feed();
        console::flush();
        soc_tick(SAG_S);
        let start = mct.count();
        let mut resumed = true;
        match nap {
            Nap::Wfi => {
                while register(RTC_INTP) & 1 == 0 {
                    // SAFETY: suspends the core until an interrupt is pending; IRQs are masked.
                    unsafe { core::arch::asm!("dsb", "wfi", options(nostack, preserves_flags)) };
                }
            }
            Nap::Lpa => {
                let wake = Wake { eints: 0, soc_rtc: true, restart: false, overrides: LPA, idle: true };
                resumed = suspend::enter(mct, wake).is_ok_and(|report| report.resumed);
            }
            Nap::Busy => {
                while register(RTC_INTP) & 1 == 0 {
                    for _ in 0..10_000 {
                        core::hint::black_box(());
                    }
                }
            }
        }
        let vcell = gauge.read_word(max17048::REG_VCELL);
        let us = (mct.count() - start) / (soc::MCT_CLOCK_HZ as u64 / 1_000_000);
        soc_tick(0);
        say!("sag {} {:?} vcell {:?} {} us resumed {}", n, nap, vcell, us, resumed);
    }
    say!("gauge after: {:?}", gauge.read());
    say!("\nsuspend_test: sag done");
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    mmu::enable();
    pmu::set_boot_mode(BootMode::Normal);
    wdt::start(WDT_SETUP_MS);
    if SAVE {
        storage::init();
    }
    console::flush();
    say!(
        "
suspend_test: RST_STAT {:#x}, INFORM0 {:#x}, INFORM1 {:#x}",
        register(soc::PMU_BASE + 0x404),
        register(0x0207_3008),
        register(0x0207_300C)
    );
    say!(
        "\nsuspend_test: Exynos 5410 rev {:#x}, {:?} core {} of cluster {}, resume entry {:#x}",
        chipid::revision(),
        cpu::core_type(),
        cpu::id(),
        cpu::cluster(),
        suspend::resume_address()
    );

    if DUMP_ONLY {
        say!("SYSRAM NS page, 0x02073000:");
        for line in 0..128 {
            let words: [u32; 8] = core::array::from_fn(|n| register(0x0207_3000 + 32 * line + 4 * n));
            say!("{:03x}: {:08x?}", 32 * line, words);
        }
        keep_log("");
        console::flush();
        pmu::restart(BootMode::Normal);
    }
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    let rtc = Rtc::new();

    say!("display off: {:?}", display::power_off());
    if WATCH {
        say!("CPU1 to watch the sleep: {:?}", smp::start_cpu(1, watcher));
    }
    domains_off(mct);
    // The GPIO banks the sleep saves, read one by one: one in a block that is off stops the bus.
    for (name, base, banks) in [("LB", soc::GPIO_LB_BASE, 9), ("RT", soc::GPIO_RT_BASE, 31)] {
        println!("GPIO {} at {:#x}, {} banks:", name, base, banks);
        console::flush();
        let con: [u32; 31] = core::array::from_fn(|n| if n < banks { register(base + 0x20 * n) } else { 0 });
        say!("  CON {:x?}", &con[..banks]);
    }
    for offset in [0x00, 0x20, 0x60, 0x80, 0xC0] {
        println!("GPIO C2C {:#x}:", soc::GPIO_C2C_BASE + offset);
        console::flush();
        say!("  CON {:#x}", register(soc::GPIO_C2C_BASE + offset));
    }
    bcm4335::power_off();

    if SAG {
        compare_sag(mct);
        keep_log("");
        console::flush();
        pmu::restart(BootMode::Normal);
    }
    let mut resumed = 0;
    for n in 1..=ROUNDS {
        wdt::feed();
        let back = round(n, mct, &pmic, &rtc);
        keep_log("");
        if back {
            resumed += 1;
        } else {
            break;
        }
        mct.delay_ms(2000);
    }
    say!(
        "\nsuspend_test: {} of {} sleeps came back: {}",
        resumed,
        ROUNDS,
        if resumed == ROUNDS { "PASS" } else { "FAIL" }
    );
    keep_log("");
    console::flush();
    pmu::restart(BootMode::Normal)
}
