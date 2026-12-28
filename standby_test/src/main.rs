//! The S2MPS11's real-time clock ([`rtc`]), and standby on the power key ([`standby`]).
//!
//! At start: the clock's registers as they are, read twice 2 s apart (it must have moved by
//! 2 s), the PMIC's power-on and power-off causes. Then the display is brought up on our own
//! buffer at 10% brightness, the A15 clock gets voltage scaling, and the program waits for the
//! power key and the console.
//!
//! Cores 1-3 run a worker that counts and records the longest gap between two of its rounds:
//! parked through standby ([`standby::allow_parking`]), that gap is the standby's length. The
//! touch screen and touch keys run through [`Input`]; touches and key presses are printed.
//!
//! - A short press of the power key: standby ([`standby::enter`]) until the next press, with
//!   the display, the touch screen and keys, WiFi (left off: `r` restarts into `uart_boot`,
//!   which starts it again) and cores 1-3; the report, the workers' gaps, and the clock read
//!   again, against the MCT's time.
//! - A long press (2 s): power off.
//! - Console: `set YYYY-MM-DD HH:MM:SS` sets the clock (UTC) and reads it back; `read` or an
//!   empty line reads it; `r` restart, `d` download mode.
//!
//! - Console `wifi`: joins the network of `firmware/wifi/network.txt` with the firmware built
//!   in from there, takes a DHCP lease and answers pings; a short press of the power key then
//!   goes into standby with the chip running (it is held in reset), and the network is joined
//!   again afterwards, round after round ([`net`]).
//!
//! Nothing is written to the clock without a `set` command.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use exynos_5410_rs::asv::Asv;
use exynos_5410_rs::drivers::bcm4335;
use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::fimd::Framebuffer;
use exynos_5410_rs::drivers::gic::Gic;
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::mmc::{self, Mmc};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::rtc::Rtc;
use exynos_5410_rs::drivers::s2mps11::{REG_OFFSRC, REG_PWRONSRC, S2mps11};
use exynos_5410_rs::drivers::s6e8fa0::{self, aid};
use exynos_5410_rs::drivers::wdt;
use exynos_5410_rs::input::{Config, EventKind, Input, Phase};
use exynos_5410_rs::standby::{self, Options, PowerButton, Press, Screen};
use exynos_5410_rs::time::DateTime;
use exynos_5410_rs::{BootArgs, console, cpufreq, irq, mmu, print, println, smp, soc};

mod net;

exynos_5410_rs::entry!(main);

/// Our buffer: free DRAM above SBOOT's (0x67000000, 8 MiB).
const FB: Framebuffer = Framebuffer::new(0x6800_0000, 1080, 1920);
/// 10% of the panel's 300 nit: the battery.
const BRIGHTNESS_NIT: u8 = 25;
/// Shown next to UTC: Turkey is UTC+3 all year.
const UTC_OFFSET_SECONDS: i64 = 3 * 3600;
const LINE_MAX: usize = 40;
const POLL_MS: u64 = 5;

/// Whether standby waits in LPA; the console's `lpa` and `wfi` choose.
static LPA: AtomicBool = AtomicBool::new(true);
/// The watchdog over a standby: a hang in it restarts the phone. Whether it counts in LPA is not
/// known: a standby here is to be shorter than this.
const WATCHDOG_MS: u32 = 30_000;

/// The console's `t`: a standby that ends by itself after this long.
const TIMED_S: u32 = 5;

/// Rounds of each worker, and the longest gap between two of its rounds, in MCT counts.
static ROUNDS: [AtomicU32; soc::CPU_COUNT] = [const { AtomicU32::new(0) }; soc::CPU_COUNT];
static GAP: [AtomicU64; soc::CPU_COUNT] = [const { AtomicU64::new(0) }; soc::CPU_COUNT];

fn worker(core: usize) -> ! {
    Gic::new().init_this_cpu();
    standby::allow_parking();
    let mct = Mct::new();
    let mut last = mct.count();
    loop {
        for _ in 0..1000 {
            core::hint::spin_loop();
        }
        let now = mct.count();
        GAP[core].fetch_max(now - last, Ordering::Relaxed);
        last = now;
        ROUNDS[core].fetch_add(1, Ordering::Relaxed);
    }
}

fn workers() -> [(u32, u64); soc::CPU_COUNT] {
    core::array::from_fn(|n| (ROUNDS[n].load(Ordering::Relaxed), GAP[n].swap(0, Ordering::Relaxed) / 24_000))
}

fn show(rtc: Rtc, mct: Mct) -> Option<DateTime> {
    match rtc.read(mct) {
        Ok(reading) => {
            print!(
                "RTC: CTRL {:#04x}, UPDATE {:#04x}, CAP_SEL {:#04x} ({}), registers {:02x?}: ",
                reading.control,
                reading.update,
                reading.cap_sel,
                if reading.is_set() { "set" } else { "never set" },
                reading.raw
            );
            match reading.time() {
                Some(time) => {
                    println!("{} UTC, {} UTC+3", time, time.add_seconds(UTC_OFFSET_SECONDS));
                    Some(time)
                }
                None => {
                    println!("no valid time");
                    None
                }
            }
        }
        Err(error) => {
            println!("RTC ERROR {:?}", error);
            None
        }
    }
}

/// The decimal number in `text[start..start + digits]`, all digits.
fn number(text: &[u8], start: usize, digits: usize) -> Option<u16> {
    text.get(start..start + digits)?
        .iter()
        .try_fold(0u16, |value, byte| byte.is_ascii_digit().then(|| value * 10 + u16::from(byte - b'0')))
}

/// `YYYY-MM-DD HH:MM:SS`, exactly.
fn parse(text: &[u8]) -> Option<DateTime> {
    if text.len() != 19
        || text[4] != b'-'
        || text[7] != b'-'
        || text[10] != b' '
        || text[13] != b':'
        || text[16] != b':'
    {
        return None;
    }
    let time = DateTime {
        year: number(text, 0, 4)?,
        month: number(text, 5, 2)? as u8,
        day: number(text, 8, 2)? as u8,
        hour: number(text, 11, 2)? as u8,
        minute: number(text, 14, 2)? as u8,
        second: number(text, 17, 2)? as u8,
    };
    time.is_valid().then_some(time)
}

/// Block 1 of the eMMC (the partition table's header), read only: its first eight bytes, "EFI PART".
fn emmc_check() -> Result<[u8; 8], mmc::Error> {
    let mut block = [0u8; 512];
    Mmc::new()?.read_blocks(1, &mut block)?;
    Ok(core::array::from_fn(|n| block[n]))
}

fn restart(mode: BootMode) -> ! {
    if cpufreq::voltage_scaling() {
        let _ = cpufreq::disable_voltage_scaling();
    }
    console::flush();
    pmu::restart(mode)
}

fn command(rtc: Rtc, mct: Mct, line: &[u8], button: &mut PowerButton, screen: Screen, input: &mut Input) {
    match line {
        b"wifi" => net::session(rtc, mct, button, screen, input),
        b"" | b"read" => {
            show(rtc, mct);
        }
        b"s" => standby_once(rtc, mct, button, screen, input, None),
        b"t" => standby_once(rtc, mct, button, screen, input, Some(TIMED_S)),
        b"lpa" | b"wfi" => {
            LPA.store(line == b"lpa", Ordering::Relaxed);
            println!("standby waits in {}", if line == b"lpa" { "LPA" } else { "wfi" });
        }
        b"r" => restart(BootMode::Normal),
        b"d" => restart(BootMode::Download),
        _ => match line.strip_prefix(b"set ").and_then(parse) {
            Some(time) => {
                match rtc.set(mct, time) {
                    Ok(Some(us)) => {
                        println!("set {} (weekday {}): WUDR cleared {} us after the 1 ms", time, time.weekday(), us)
                    }
                    Ok(None) => println!("set {}: WUDR still set after 100 ms", time),
                    Err(error) => println!("set FAILED: {:?}", error),
                }
                show(rtc, mct);
            }
            None => println!("? r, d, s, t, lpa, wfi, read, wifi, set YYYY-MM-DD HH:MM:SS"),
        },
    }
}

pub(crate) fn standby_once(
    rtc: Rtc,
    mct: Mct,
    button: &mut PowerButton,
    screen: Screen,
    input: &mut Input,
    wake_after_s: Option<u32>,
) {
    let rtc_before = show(rtc, mct);
    println!("Workers before (rounds, longest gap in ms): {:?}", workers());
    println!("WiFi pins before: {:?}", bcm4335::pin_state());
    let mct_before = mct.micros();
    println!("eMMC block 1 before: {:?}", emmc_check());
    println!("Standby (LPA {}): press the power key to come back", LPA.load(Ordering::Relaxed));
    console::flush();
    let options = Options {
        screen: Some(screen),
        input: Some(input),
        wifi_off: true,
        park_cores: true,
        lpa: LPA.load(Ordering::Relaxed),
        wake_after_s,
    };
    wdt::start(WATCHDOG_MS);
    let result = standby::enter(mct, button, options);
    wdt::stop();
    let elapsed_us = mct.micros() - mct_before;
    println!("{:?}", result);
    if let Ok(report) = result {
        println!(
            "Standby {} ms, {} ms of it asleep ({}%), {} wake-ups; A15 {} -> {} -> {} MHz; display back in {} ms",
            report.standby_us / 1000,
            report.slept_us / 1000,
            report.slept_us * 100 / report.standby_us.max(1),
            report.wakes,
            report.before_hz / 1_000_000,
            report.standby_hz / 1_000_000,
            report.after_hz / 1_000_000,
            report.display_on_us / 1000
        );
        println!(
            "Cores parked {:#06b}, not parked {:#06b}, stuck {:#06b}; input back {:?}; WiFi off {}",
            report.parked, report.not_parked, report.stuck, report.input_on, report.wifi_off
        );
    }
    println!("eMMC block 1 after: {:?}", emmc_check());
    println!("Workers after (rounds, longest gap in ms): {:?}", workers());
    println!("WiFi pins after: {:?}", bcm4335::pin_state());
    let rtc_after = show(rtc, mct);
    if let (Some(before), Some(after)) = (rtc_before, rtc_after) {
        let rtc_s = after.to_unix() - before.to_unix();
        let mct_s = (elapsed_us / 1_000_000) as i64;
        println!(
            "RTC moved {} s, the MCT {}.{:03} s: {}",
            rtc_s,
            mct_s,
            elapsed_us / 1000 % 1000,
            if (rtc_s - mct_s).abs() <= 1 { "OK" } else { "MISMATCH" }
        );
    }
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== standby_test ===");
    mmu::enable();
    irq::init();

    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    println!("PMIC: PWRONSRC {:x?}, OFFSRC {:x?}", pmic.read(REG_PWRONSRC), pmic.read(REG_OFFSRC));
    let rtc = Rtc::new();
    let first = show(rtc, mct);
    mct.delay_ms(2000);
    let second = show(rtc, mct);
    if let (Some(first), Some(second)) = (first, second) {
        let moved = second.to_unix() - first.to_unix();
        println!("Over 2 s the clock moved {} s: {}", moved, if (1..=3).contains(&moved) { "OK" } else { "MISMATCH" });
    }

    let calibration = s6e8fa0::read_calibration(&Dsim::new());
    if let Err(error) = &calibration {
        println!("reading the panel's calibration failed: {:?}", error);
    }
    let calibration = calibration.ok();
    let level = aid::level_for_brightness(BRIGHTNESS_NIT);
    let height = FB.height / 4;
    for (i, color) in [0x00_10_20_40u32, 0x00_20_40_10, 0x00_40_10_20, 0x00_30_30_30].into_iter().enumerate() {
        FB.fill_rect(0, i as u32 * height, FB.width, height, color);
    }
    let begin = mct.micros();
    let result = display::init(&FB, calibration.as_ref(), level);
    println!("display::init at {} nit: {:?} in {} ms", aid::nit(level), result, (mct.micros() - begin) / 1000);
    let screen = Screen { fb: &FB, calibration: calibration.as_ref(), level };

    let mut input = Input::start(Config { touch: true, touch_keys: true, buttons: false, console: false });
    println!("input: {:?}", input.started());
    irq::enable();
    for core in 1..soc::CPU_COUNT {
        if let Err(error) = smp::start_cpu(core, worker) {
            println!("core {} FAILED to start: {:?}", core, error);
        }
    }

    match cpufreq::init() {
        Some(ceiling) => {
            println!("A15 ceiling {} MHz", ceiling);
            println!("voltage scaling: {:?}", cpufreq::enable_voltage_scaling(&Asv::read()));
        }
        None => println!("cpufreq::init: not on an A15"),
    }

    let mut button = PowerButton::new();
    println!(
        "standby_test ready. Power key: short press standby, long press power off. Console: set YYYY-MM-DD HH:MM:SS, read, wifi, s (standby), t (standby for 5 s), lpa, wfi, r, d"
    );
    print!("> ");
    let uart = console::uart();
    let mut line = [0u8; LINE_MAX];
    let mut length = 0;
    loop {
        match button.poll(mct) {
            Some(Press::Short) => {
                println!();
                standby_once(rtc, mct, &mut button, screen, &mut input, None);
                print!("> ");
            }
            Some(Press::Long) => {
                println!("\nLong press: power off");
                if cpufreq::voltage_scaling() {
                    let _ = cpufreq::disable_voltage_scaling();
                }
                console::flush();
                pmu::power_off();
            }
            None => {}
        }
        while let Some(event) = input.poll() {
            match event.kind {
                EventKind::Touch { slot, phase: phase @ (Phase::Down | Phase::Up), x, y } => {
                    println!(
                        "
touch {} {:?} at {}, {}",
                        slot, phase, x, y
                    )
                }
                EventKind::Button { button, pressed } => println!(
                    "
{:?} {}",
                    button,
                    if pressed { "down" } else { "up" }
                ),
                _ => {}
            }
        }
        while let Some(byte) = uart.try_read_byte() {
            match byte {
                b'\r' | b'\n' => {
                    println!();
                    command(rtc, mct, &line[..length], &mut button, screen, &mut input);
                    length = 0;
                    print!("> ");
                }
                0x08 | 0x7F => {
                    if length > 0 {
                        length -= 1;
                        print!("\x08 \x08");
                    }
                }
                _ if length < LINE_MAX => {
                    line[length] = byte;
                    length += 1;
                    print!("{}", byte as char);
                }
                _ => {}
            }
        }
        mct.delay_ms(POLL_MS);
    }
}
