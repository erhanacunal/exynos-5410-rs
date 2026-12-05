//! The charging screen, when SBOOT starts this because a charger was plugged into a phone that
//! was off: as the stock firmware's (`lpm`), a battery filling green with the charge in
//! percent under it, for [`SHOW_MS`], then the screen off until the power key: the display
//! and its supplies off, the A15s at [`standby::STANDBY_MHZ`], the key, the UART and the cable
//! still looked at every [`DARK_POLL_MS`].
//!
//! - A short press of the power key shows it again for [`SHOW_MS`].
//! - A long press (2 s) turns the phone on: [`run`] returns, and the power-on goes on as any
//!   other (WiFi, then the saved application).
//! - The cable pulled out: power off, as the stock firmware does.
//! - Keys on the UART, the screen on or off: `r`, `d`, `p`, `i` as ever; `b` turns the phone
//!   on as a long press does.
//!
//! What says it is such a power-on: `androidboot.mode=charger` on SBOOT's command line
//! (measured, I9500XXUHOH6: there is no `lpcharge=1`); or a build with `UART_BOOT_CHARGE=1`,
//! to try the screen by running that build from RAM ([`simulated`]): it does not power off
//! when no cable is in at its start.

use exynos_5410_rs::atags::Atags;
use exynos_5410_rs::drivers::display;
use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::fimd::{Framebuffer, Window};
use exynos_5410_rs::drivers::max17048::Max17048;
use exynos_5410_rs::drivers::max77803::{ChargeState, Max77803};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu;
use exynos_5410_rs::drivers::s6e8fa0::{self, aid};
use exynos_5410_rs::standby::{self, PowerButton, Press};
use exynos_5410_rs::{BootArgs, console, cpufreq, println};

/// How long the screen stays on after the power-on or a press of the power key.
const SHOW_MS: u64 = 8000;
/// The screen's brightness, in nit: dim, as the stock charging screen.
const BRIGHTNESS_NIT: u8 = 60;
/// One step of the animation.
const FRAME_MS: u64 = 33;
/// The fill rising from the charge to the top.
const RISE_MS: u64 = 1500;
/// The battery full before it starts again from the charge.
const HOLD_MS: u64 = 500;
/// How often the key, the UART and the cable are looked at while the screen is off.
const DARK_POLL_MS: u64 = 5;
/// How often the gauge and the charger are read.
const READ_MS: u64 = 1000;
/// Our own buffer, if SBOOT's is not a whole screen: free DRAM above SBOOT's (8 MiB at
/// `0x67000000`).
const OWN_FB: Framebuffer = Framebuffer::new(0x6800_0000, display::WIDTH, display::HEIGHT);

const BLACK: u32 = 0x00_00_00_00;
const OUTLINE: u32 = 0x00_E0_E0_E0;
const GREEN: u32 = 0x00_3D_DC_84;
const DARK_GREEN: u32 = 0x00_1E_8E_50;
const LOW: u32 = 0x00_F4_43_36;
const TEXT: u32 = 0x00_FF_FF_FF;

/// The battery's body: its outline's box and thickness.
const BODY_W: u32 = 420;
const BODY_H: u32 = 760;
const BODY_X: u32 = (display::WIDTH - BODY_W) / 2;
const BODY_Y: u32 = 520;
const LINE: u32 = 24;
/// The terminal on top.
const CAP_W: u32 = 160;
const CAP_H: u32 = 50;
/// Between the outline and the fill.
const GAP: u32 = 16;
const INNER_X: u32 = BODY_X + LINE + GAP;
const INNER_Y: u32 = BODY_Y + LINE + GAP;
const INNER_W: u32 = BODY_W - 2 * (LINE + GAP);
const INNER_H: u32 = BODY_H - 2 * (LINE + GAP);
/// The percentage under it: a 5 by 7 font, each dot this many pixels.
const DOT: u32 = 16;
const TEXT_Y: u32 = BODY_Y + BODY_H + 120;
/// Below this the fill is red.
const LOW_PERCENT: u32 = 15;

/// Whether this build pretends every power-on is a charger's.
pub fn simulated() -> bool {
    option_env!("UART_BOOT_CHARGE") == Some("1")
}

/// Whether SBOOT started this for a charger plugged into a phone that was off.
pub fn requested(args: &BootArgs) -> bool {
    if simulated() {
        return true;
    }
    let Some(cmdline) = Atags::new(args.r2).and_then(|tags| tags.cmdline()) else { return false };
    cmdline.split(' ').any(|word| word == "androidboot.mode=charger")
}

/// What the gauge and the charger said last.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Battery {
    /// 0 to 100.
    percent: u32,
    full: bool,
    cable: bool,
}

fn read_battery(gauge: Max17048, charger: Max77803, last: Option<Battery>) -> Battery {
    let percent = match gauge.read() {
        Ok(reading) => (reading.soc_centipercent() / 100).min(100),
        Err(_) => last.map_or(0, |b| b.percent),
    };
    let (full, cable) = match charger.charger_status() {
        Ok(status) => (matches!(status.state(), ChargeState::Full(_)), status.cable() || status.wireless()),
        Err(_) => last.map_or((false, true), |b| (b.full, b.cable)),
    };
    Battery { percent, full: full || percent >= 100, cable }
}

/// The screen: the buffer it scans, what it was showing drawn over once.
struct Painter {
    fb: Framebuffer,
    /// The fill's height drawn last, and its colour.
    drawn: Option<(u32, u32)>,
    percent: Option<u32>,
}

impl Painter {
    fn new(fb: Framebuffer) -> Self {
        Self { fb, drawn: None, percent: None }
    }

    /// Everything again: after the display came back, or at the start.
    fn whole(&mut self) {
        let fb = &self.fb;
        fb.clear(BLACK);
        // The outline: four sides, and the terminal.
        fb.fill_rect(BODY_X, BODY_Y, BODY_W, LINE, OUTLINE);
        fb.fill_rect(BODY_X, BODY_Y + BODY_H - LINE, BODY_W, LINE, OUTLINE);
        fb.fill_rect(BODY_X, BODY_Y, LINE, BODY_H, OUTLINE);
        fb.fill_rect(BODY_X + BODY_W - LINE, BODY_Y, LINE, BODY_H, OUTLINE);
        fb.fill_rect((display::WIDTH - CAP_W) / 2, BODY_Y - CAP_H, CAP_W, CAP_H, OUTLINE);
        fb.flush();
        self.drawn = None;
        self.percent = None;
    }

    /// The fill `height` pixels high from the bottom, the charge's part of it in `level`
    /// pixels darker under the rising part.
    fn fill(&mut self, height: u32, level: u32, color: u32) {
        let height = height.min(INNER_H);
        if self.drawn == Some((height, color)) {
            return;
        }
        let fb = &self.fb;
        let top = INNER_Y + INNER_H - height;
        fb.fill_rect(INNER_X, INNER_Y, INNER_W, INNER_H - height, BLACK);
        let level = level.min(height);
        fb.fill_rect(INNER_X, top, INNER_W, height - level, color);
        let below = if color == GREEN && level < height { DARK_GREEN } else { color };
        fb.fill_rect(INNER_X, INNER_Y + INNER_H - level, INNER_W, level, below);
        fb.flush_rows(INNER_Y, INNER_H);
        self.drawn = Some((height, color));
    }

    /// `percent` and a per cent sign, centred under the battery.
    fn percent(&mut self, percent: u32) {
        if self.percent == Some(percent) {
            return;
        }
        let mut glyphs = [0u8; 4];
        let mut count = 0;
        let mut digits = [0u8; 3];
        let mut n = percent;
        let mut len = 0;
        loop {
            digits[len] = (n % 10) as u8;
            len += 1;
            n /= 10;
            if n == 0 {
                break;
            }
        }
        for &digit in digits[..len].iter().rev() {
            glyphs[count] = digit;
            count += 1;
        }
        glyphs[count] = PERCENT;
        count += 1;
        let advance = 6 * DOT;
        let width = count as u32 * advance - DOT;
        let fb = &self.fb;
        fb.fill_rect(0, TEXT_Y, display::WIDTH, 7 * DOT, BLACK);
        let mut x = (display::WIDTH - width) / 2;
        for &glyph in &glyphs[..count] {
            for (row, bits) in FONT[glyph as usize].iter().enumerate() {
                for column in 0..5 {
                    if bits & (0x10 >> column) != 0 {
                        fb.fill_rect(x + column * DOT, TEXT_Y + row as u32 * DOT, DOT, DOT, TEXT);
                    }
                }
            }
            x += advance;
        }
        fb.flush_rows(TEXT_Y, 7 * DOT);
        self.percent = Some(percent);
    }

    /// The frame `ms` into the animation.
    fn frame(&mut self, battery: Battery, ms: u64) {
        let level = INNER_H * battery.percent / 100;
        let color = if battery.percent < LOW_PERCENT && !battery.full { LOW } else { GREEN };
        let height = if battery.full || !battery.cable {
            if battery.full { INNER_H } else { level }
        } else {
            let t = ms % (RISE_MS + HOLD_MS);
            if t >= RISE_MS { INNER_H } else { level + ((INNER_H - level) as u64 * t / RISE_MS) as u32 }
        };
        self.fill(height, level, color);
        self.percent(battery.percent);
    }
}

/// The index of `%` in [`FONT`].
const PERCENT: u8 = 10;
/// 0-9 and %, 5 by 7, a row a byte, the left dot in bit 4.
const FONT: [[u8; 7]; 11] = [
    [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
    [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
    [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
    [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
    [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
    [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
    [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
    [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
    [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
    [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
    [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
];

/// Why the screen went off, or what ended the charging screen.
enum Leave {
    /// [`SHOW_MS`] passed.
    Timeout,
    /// Turn the phone on.
    PowerOn,
}

/// Shows the charging screen until the phone is to be turned on; powers off if the cable goes.
/// Needs the MMU on. Returns with the screen black, the display on.
pub fn run(mct: Mct, args: &BootArgs) {
    println!("uart_boot: charging{}: the power key held turns the phone on", if simulated() { " (simulated)" } else { "" });
    cpufreq::init();
    let gauge = Max17048::new();
    gauge.init();
    let charger = Max77803::new();
    charger.init();

    // SBOOT's display is on: its calibration is read now, its buffer drawn into.
    let calibration = s6e8fa0::read_calibration(&Dsim::new()).ok();
    let level = aid::level_for_brightness(BRIGHTNESS_NIT);
    let sboot = Window::all()
        .filter_map(|window| window.framebuffer())
        .find(|fb| fb.width == display::WIDTH && fb.height == display::HEIGHT);
    let fb = match sboot {
        Some(fb) => {
            if let Some(calibration) = &calibration {
                let _ = display::set_brightness(calibration, level);
            }
            fb
        }
        None => {
            println!("uart_boot: charging: SBOOT's framebuffer is not a whole screen; ours");
            OWN_FB.clear(BLACK);
            OWN_FB.flush();
            if let Err(error) = display::init(&OWN_FB, calibration.as_ref(), level) {
                println!("uart_boot: charging: display {:?}", error);
            }
            OWN_FB
        }
    };
    let mut painter = Painter::new(fb);
    let mut battery = read_battery(gauge, charger, None);
    // Pulling the cable powers off only if one was in at the start: a simulated run may have none.
    let watch_cable = battery.cable;
    println!("uart_boot: charging: {} %, cable {}, full {}", battery.percent, battery.cable, battery.full);
    let mut button = PowerButton::new();
    loop {
        painter.whole();
        let leave = show(mct, &mut painter, &mut battery, &mut button, gauge, charger, watch_cable, args);
        if let Leave::PowerOn = leave {
            break;
        }
        if let Err(error) = display::power_off() {
            println!("uart_boot: charging: display off {:?}", error);
            continue;
        }
        let leave = dark(mct, &mut battery, &mut button, gauge, charger, watch_cable, args);
        if let Err(error) = display::power_on(&fb, calibration.as_ref(), level) {
            println!("uart_boot: charging: display on {:?}", error);
        }
        if let Leave::PowerOn = leave {
            break;
        }
    }
    println!("uart_boot: charging: turning the phone on");
    fb.clear(BLACK);
    fb.flush();
    // The key is still down after a long press: let it go first, so nothing after takes it
    // for a press of its own.
    while button.is_down() {
        mct.delay_ms(10);
    }
}

/// The animation for [`SHOW_MS`], unless the phone is to be turned on first.
#[allow(clippy::too_many_arguments)]
fn show(
    mct: Mct,
    painter: &mut Painter,
    battery: &mut Battery,
    button: &mut PowerButton,
    gauge: Max17048,
    charger: Max77803,
    watch_cable: bool,
    args: &BootArgs,
) -> Leave {
    let uart = console::uart();
    let begin = mct.micros() / 1000;
    let mut last_read = begin;
    let mut last_frame = None;
    loop {
        let now = mct.micros() / 1000;
        match button.poll(mct) {
            Some(Press::Long) => return Leave::PowerOn,
            // A press while it shows: off now, as the stock screen.
            Some(Press::Short) => return Leave::Timeout,
            None => {}
        }
        while let Some(byte) = uart.try_read_byte() {
            match byte {
                b'b' => return Leave::PowerOn,
                b'i' => crate::report(args),
                b'r' | b'd' | b'p' => crate::key(byte, args),
                _ => {}
            }
        }
        if now - last_read >= READ_MS {
            last_read = now;
            *battery = read_battery(gauge, charger, Some(*battery));
            if watch_cable && !battery.cable {
                unplugged();
            }
        }
        if last_frame.is_none_or(|last| now - last >= FRAME_MS) {
            last_frame = Some(now);
            painter.frame(*battery, now - begin);
        }
        if now - begin >= SHOW_MS && !button.is_down() {
            return Leave::Timeout;
        }
    }
}

/// The screen off, the A15s slow, until the power key (or `b`) says otherwise: [`Leave::Timeout`]
/// to show the screen again, [`Leave::PowerOn`] to turn the phone on. The clock is put back.
fn dark(
    mct: Mct,
    battery: &mut Battery,
    button: &mut PowerButton,
    gauge: Max17048,
    charger: Max77803,
    watch_cable: bool,
    args: &BootArgs,
) -> Leave {
    let before_mhz = (cpufreq::arm_hz() + 500_000) / 1_000_000;
    let slowed =
        cpufreq::ceiling_mhz() != 0 && before_mhz != standby::STANDBY_MHZ && cpufreq::set_mhz(standby::STANDBY_MHZ).is_ok();
    let uart = console::uart();
    let mut last_read = mct.micros() / 1000;
    let leave = 'dark: loop {
        match button.poll(mct) {
            Some(Press::Long) => break Leave::PowerOn,
            Some(Press::Short) => break Leave::Timeout,
            None => {}
        }
        while let Some(byte) = uart.try_read_byte() {
            match byte {
                b'b' => break 'dark Leave::PowerOn,
                b'i' => crate::report(args),
                b'r' | b'd' | b'p' => crate::key(byte, args),
                _ => {}
            }
        }
        let now = mct.micros() / 1000;
        if now - last_read >= READ_MS {
            last_read = now;
            *battery = read_battery(gauge, charger, Some(*battery));
            if watch_cable && !battery.cable {
                unplugged();
            }
        }
        mct.delay_ms(DARK_POLL_MS);
    };
    if slowed && let Err(error) = cpufreq::set_mhz(cpufreq::floor_level(before_mhz).mhz) {
        println!("uart_boot: charging: the clock back {:?}", error);
    }
    leave
}

fn unplugged() -> ! {
    println!("uart_boot: charging: the cable is out, powering off");
    console::flush();
    pmu::power_off()
}
