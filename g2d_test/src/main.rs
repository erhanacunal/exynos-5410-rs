//! FIMG2D, the 2D engine (`drivers::g2d`, item 3 of `docs/PLAN.md`'s graphics plan).
//!
//! First what the bootloader left: the clock gate, the System MMU, the engine's registers.
//! Then, on buffers in DRAM at [`MEMORY`], each checked pixel by pixel against a model on the
//! CPU and timed:
//!
//! - a full-screen fill and copy, against the CPU doing the same;
//! - a copy of a rectangle to another place, the pixels around it untouched;
//! - the rotations and flips; the source pattern holds each pixel's coordinates, so a wrong
//!   mapping prints where the pixels came from;
//! - scaling up and down, nearest and bilinear;
//! - blending (source over, global alpha, a solid colour over), RGB565 to XRGB8888.
//!
//! - batches of command lists: 1000 small fills in one start, and a scene of fills, scaled,
//!   rotated and blended blits drawn both ways, compared pixel by pixel.
//!
//! Then a picture on the screen, made by the engine, the panel at 10 % brightness.
//!
//! Keys afterwards: `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::fimd::Window;
use exynos_5410_rs::drivers::g2d::{self, Batch, Blit, Format, G2d, Op, Rect, Rotation, Scaling, Surface};
use exynos_5410_rs::drivers::mct::{LocalTimer, Mct};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s6e8fa0::{self, Brightness, aid};
use exynos_5410_rs::{BootArgs, console, irq, mmu, print, println, soc};

exynos_5410_rs::entry!(main);

/// Free DRAM for the buffers: above the images and below the bootloader's framebuffer.
const MEMORY: usize = 0x5800_0000;
/// Each buffer's room: a full screen of 32-bit pixels fits.
const SLOT: usize = 16 << 20;
const W: u32 = 1080;
const H: u32 = 1920;
/// The timer tick that bounds a wait for a hung engine.
const TICK_HZ: u32 = 100;

fn on_tick(_id: u16) {
    LocalTimer::new(0).clear_interrupt();
}

/// The panel's brightness in the tests, nit.
const BRIGHTNESS: u8 = 25;

/// The pattern: each pixel holds its coordinates, `x | y << 11` (24 bits).
fn pattern(x: u32, y: u32) -> u32 {
    x | (y << 11)
}

fn decode(p: u32) -> (u32, u32) {
    (p & 0x7FF, (p >> 11) & 0x7FF)
}

fn get(s: &Surface, x: u32, y: u32) -> u32 {
    let a = s.base + y as usize * s.stride as usize + (x * s.format.bytes()) as usize;
    // SAFETY: inside the surface, DRAM no Rust object uses (`MEMORY` or the framebuffer).
    unsafe {
        match s.format.bytes() {
            4 => (a as *const u32).read_volatile(),
            2 => (a as *const u16).read_volatile() as u32,
            _ => (a as *const u8).read_volatile() as u32,
        }
    }
}

fn set(s: &Surface, x: u32, y: u32, v: u32) {
    let a = s.base + y as usize * s.stride as usize + (x * s.format.bytes()) as usize;
    // SAFETY: as in `get`.
    unsafe {
        match s.format.bytes() {
            4 => (a as *mut u32).write_volatile(v),
            2 => (a as *mut u16).write_volatile(v as u16),
            _ => (a as *mut u8).write_volatile(v as u8),
        }
    }
}

fn cpu_fill(s: &Surface, v: u32) {
    for y in 0..s.height {
        for x in 0..s.width {
            set(s, x, y, v);
        }
    }
}

/// Mismatches against `expect` over the rectangle (only the low 24 bits if `rgb`); prints the
/// first few. Returns the count.
fn check(name: &str, s: &Surface, r: Rect, rgb: bool, expect: impl Fn(u32, u32) -> u32) -> u32 {
    let mask = if rgb { 0x00FF_FFFF } else { 0xFFFF_FFFF };
    let mut bad = 0;
    for y in r.y..r.y + r.height {
        for x in r.x..r.x + r.width {
            let got = get(s, x, y);
            let want = expect(x, y);
            if got & mask != want & mask {
                if bad < 4 {
                    println!("  {}: ({}, {}) got {:#010x} want {:#010x}", name, x, y, got, want);
                }
                bad += 1;
            }
        }
    }
    bad
}

fn verdict(name: &str, bad: u32, pixels: u32) {
    if bad == 0 {
        println!("{}: {} pixels exact", name, pixels);
    } else {
        println!("{}: {} of {} pixels wrong", name, bad, pixels);
    }
}

fn rate(bytes: u64, us: u64) -> u64 {
    if us == 0 { 0 } else { bytes / us }
}

fn report_state() {
    println!("CLKGATE_IP_G2D {:#010x}, CLK_DIV_G2D {:#010x}", g2d::clock_gate(), g2d::clock_divider());
    match g2d::sysmmu() {
        Some((ctrl, status, version)) => {
            println!("System MMU: CTRL {:#010x} STATUS {:#010x} VERSION {:#010x}", ctrl, status, version)
        }
        None => println!("System MMU: gate closed"),
    }
    if g2d::is_clocked() {
        dump("as the bootloader left it");
    } else {
        println!("G2D: gate closed");
    }
}

fn dump(when: &str) {
    println!("G2D registers, {}:", when);
    for (first, end) in g2d::DUMP_RANGES {
        let mut offset = first;
        while offset < end {
            print!("  [{:#05x}]", offset);
            for i in 0..4 {
                print!(" {:08x}", g2d::read(offset + i * 4));
            }
            println!();
            offset += 16;
        }
    }
}

fn main(_args: BootArgs) -> ! {
    mmu::enable();
    let mct = Mct::new();
    mct.start();
    println!("\n=== g2d_test ===");
    report_state();

    irq::init();
    irq::register(soc::MCT_LOCAL0_IRQ, on_tick);
    LocalTimer::new(0).start_periodic(soc::MCT_CLOCK_HZ / TICK_HZ);
    let g = G2d::new();
    irq::enable();
    println!("after the gate and a reset: CLKGATE_IP_G2D {:#010x}", g2d::clock_gate());
    dump("after the reset");

    let a = Surface::new(MEMORY, W, H, Format::Xrgb8888);
    let b = Surface::new(MEMORY + SLOT, W, H, Format::Xrgb8888);
    let c = Surface::new(MEMORY + 2 * SLOT, 256, 256, Format::Argb8888);
    let d = Surface::new(MEMORY + 3 * SLOT, 256, 256, Format::Rgb565);
    let screen_bytes = (W * H * 4) as u64;

    let begin = mct.micros();
    for y in 0..H {
        for x in 0..W {
            set(&a, x, y, pattern(x, y));
        }
    }
    println!("CPU: pattern written in {} us", mct.micros() - begin);

    // Fill.
    let begin = mct.micros();
    cpu_fill(&b, 0x0012_3456);
    mmu::clean_dcache_range(b.base, (W * H * 4) as usize);
    let cpu_us = mct.micros() - begin;
    let begin = mct.micros();
    let result = g.fill(&b, b.rect(), 0x00AB_CDEF);
    let total = mct.micros() - begin;
    match result {
        Ok(()) => println!(
            "fill 1080x1920: engine {} us ({} MB/s), with the caches {} us; the CPU {} us",
            g.engine_us(),
            rate(screen_bytes, g.engine_us()),
            total,
            cpu_us
        ),
        Err(e) => {
            println!("fill: {:?}", e);
            dump("after the failed fill");
            done()
        }
    }
    println!("  top byte written: {:#04x}", get(&b, 0, 0) >> 24);
    verdict("fill", check("fill", &b, b.rect(), true, |_, _| 0x00AB_CDEF), W * H);

    // Copy, full screen.
    let begin = mct.micros();
    let result = g.blit(Some((&a, a.rect())), 0, &b, b.rect(), &Blit::COPY);
    let total = mct.micros() - begin;
    match result {
        Ok(()) => println!(
            "copy 1080x1920: engine {} us ({} MB/s read and written), with the caches {} us",
            g.engine_us(),
            rate(screen_bytes, g.engine_us()),
            total
        ),
        Err(e) => {
            println!("copy: {:?}", e);
            dump("after the failed copy");
            done()
        }
    }
    println!("  top byte written: {:#04x}", get(&b, 0, 0) >> 24);
    verdict("copy", check("copy", &b, b.rect(), true, pattern), W * H);
    let begin = mct.micros();
    for y in 0..H {
        for x in 0..W {
            set(&b, x, y, get(&a, x, y));
        }
    }
    println!("  the CPU's copy, pixel by pixel: {} us", mct.micros() - begin);

    // A rectangle elsewhere; around it untouched.
    let _ = g.fill(&b, b.rect(), 0x0055_5555);
    let src = Rect::new(100, 200, 300, 400);
    let dst = Rect::new(500, 900, 300, 400);
    report(&g, "copy 300x400", g.blit(Some((&a, src)), 0, &b, dst, &Blit::COPY));
    let around = Rect::new(dst.x - 8, dst.y - 8, dst.width + 16, dst.height + 16);
    let bad = check("rect", &b, around, true, |x, y| {
        if x >= dst.x && x < dst.x + dst.width && y >= dst.y && y < dst.y + dst.height {
            pattern(x - dst.x + src.x, y - dst.y + src.y)
        } else {
            0x0055_5555
        }
    });
    verdict("copy of a rectangle, 8 pixels around", bad, around.width * around.height);

    rotations(&g, &a, &b);
    scaling(&g, &a, &b);
    blending(&g, &a, &b, &c, &d);
    picture(&g, &a, &c, &mct);
    batches(&g, &a, &b, &c, &mct);

    // Many small blits: the interrupt's cost shows against the work.
    let before = g2d::interrupts();
    let begin = mct.micros();
    for i in 0..1000 {
        let _ = g.fill(&b, Rect::new((i % 60) * 16, (i / 60) * 16, 16, 16), i);
    }
    let us = mct.micros() - begin;
    println!(
        "1000 fills of 16x16: {} us, {} us each with the caches; the last's engine {} us; {} interrupts",
        us,
        us / 1000,
        g.engine_us(),
        g2d::interrupts() - before
    );
    let (unhandled, last) = irq::unhandled();
    println!(
        "G2D interrupts {}, timer ticks {}, unhandled {} (last {}), spurious {}",
        g2d::interrupts(),
        irq::count(soc::MCT_LOCAL0_IRQ),
        unhandled,
        last,
        irq::spurious()
    );
    done()
}

/// Where a scene is drawn: straight by the engine, or recorded into a batch.
trait Target {
    fn fill(&mut self, dst: &Surface, rect: Rect, color: u32) -> Result<(), g2d::Error>;
    fn blit(
        &mut self,
        src: Option<(&Surface, Rect)>,
        color: u32,
        dst: &Surface,
        rect: Rect,
        blit: &Blit,
    ) -> Result<(), g2d::Error>;
}

impl Target for &G2d {
    fn fill(&mut self, dst: &Surface, rect: Rect, color: u32) -> Result<(), g2d::Error> {
        G2d::fill(self, dst, rect, color)
    }
    fn blit(
        &mut self,
        src: Option<(&Surface, Rect)>,
        color: u32,
        dst: &Surface,
        rect: Rect,
        blit: &Blit,
    ) -> Result<(), g2d::Error> {
        G2d::blit(self, src, color, dst, rect, blit)
    }
}

impl Target for Batch {
    fn fill(&mut self, dst: &Surface, rect: Rect, color: u32) -> Result<(), g2d::Error> {
        Batch::fill(self, dst, rect, color)
    }
    fn blit(
        &mut self,
        src: Option<(&Surface, Rect)>,
        color: u32,
        dst: &Surface,
        rect: Rect,
        blit: &Blit,
    ) -> Result<(), g2d::Error> {
        Batch::blit(self, src, color, dst, rect, blit)
    }
}

/// A scene into `dst` (540 × 960): bands, the pattern scaled both ways, the overlay rotated and
/// blended, a translucent colour, a clipped blit, and a copy of a part drawn earlier in it.
/// Returns the fills and blits.
fn scene(t: &mut impl Target, a: &Surface, c: &Surface, dst: &Surface) -> Result<u32, g2d::Error> {
    let mut n = 0;
    for i in 0..12 {
        t.fill(dst, Rect::new(0, i * 80, 540, 80), 0x0010_2030 + i * 0x0010_0804)?;
        n += 1;
    }
    let bilinear = Blit { scaling: Scaling::Bilinear, ..Blit::COPY };
    t.blit(Some((a, Rect::new(0, 0, 400, 300))), 0, dst, Rect::new(20, 20, 260, 200), &bilinear)?;
    t.blit(Some((a, Rect::new(100, 100, 50, 40))), 0, dst, Rect::new(300, 20, 220, 180), &Blit::COPY)?;
    n += 2;
    for (i, rotation) in [Rotation::None, Rotation::Rot90, Rotation::Rot180, Rotation::Rot270].into_iter().enumerate() {
        let blit = Blit { op: Op::SrcOver, rotation, ..Blit::COPY };
        let r = Rect::new(10 + (i as u32 % 2) * 270, 250 + (i as u32 / 2) * 270, 256, 256);
        t.blit(Some((c, c.rect())), 0, dst, r, &blit)?;
        n += 1;
    }
    t.blit(None, 0x8040_2000, dst, Rect::new(50, 300, 440, 300), &Blit::op(Op::SrcOver))?;
    let clipped = Blit { op: Op::SrcOver, clip: Some(Rect::new(0, 800, 300, 100)), global_alpha: 200, ..Blit::COPY };
    t.blit(Some((c, c.rect())), 0, dst, Rect::new(100, 700, 256, 256), &clipped)?;
    // Reads what the blits above wrote.
    t.blit(Some((dst, Rect::new(0, 0, 540, 240))), 0, dst, Rect::new(0, 800, 540, 160), &bilinear)?;
    Ok(n + 3)
}

fn batches(g: &G2d, a: &Surface, b: &Surface, c: &Surface, mct: &Mct) {
    let mut batch = g.batch(MEMORY + 6 * SLOT, SLOT / 4);
    println!("batches: room for {} fills or blits", batch.capacity());

    // 1000 small fills, one start.
    let _ = g.fill(b, b.rect(), 0);
    let fill = |i: u32| Rect::new((i % 60) * 16, (i / 60) * 16, 16, 16);
    let begin = mct.micros();
    for i in 0..1000 {
        if let Err(e) = batch.fill(b, fill(i), 0x0001_0000 + i) {
            println!("recording fill {}: {:?}", i, e);
            return;
        }
    }
    let recorded = mct.micros() - begin;
    let before = g2d::interrupts();
    let begin = mct.micros();
    let result = g.run_batch(&mut batch);
    let run = mct.micros() - begin;
    match result {
        Ok(()) => println!(
            "1000 fills of 16x16 in a batch: recorded in {} us, run in {} us (engine {} us), {} interrupts (a start every 256 lists); DMA_STATUS {:#010x}",
            recorded,
            run,
            g.engine_us(),
            g2d::interrupts() - before,
            g.dma_status()
        ),
        Err(e) => {
            println!("batch of fills: {:?}, DMA_STATUS {:#010x}", e, g.dma_status());
            return;
        }
    }
    let bad = check("batch fills", b, Rect::new(0, 0, 960, 272), true, |x, y| {
        let i = (y / 16) * 60 + x / 16;
        if i < 1000 { 0x0001_0000 + i } else { 0 }
    });
    verdict("batch fills", bad, 960 * 272);

    // The same scene both ways.
    let e = Surface::new(MEMORY + 4 * SLOT, 540, 960, Format::Xrgb8888);
    let f = Surface::new(MEMORY + 5 * SLOT, 540, 960, Format::Xrgb8888);
    let begin = mct.micros();
    let direct = scene(&mut &*g, a, c, &e);
    let direct_us = mct.micros() - begin;
    let begin = mct.micros();
    let recorded = scene(&mut batch, a, c, &f);
    let record_us = mct.micros() - begin;
    let result = recorded.and_then(|n| g.run_batch(&mut batch).map(|()| n));
    let run_us = mct.micros() - begin - record_us;
    match (direct, result) {
        (Ok(n), Ok(_)) => {
            println!(
                "scene of {} fills and blits: one at a time {} us; batched, recorded in {} us, run in {} us (engine {} us)",
                n,
                direct_us,
                record_us,
                run_us,
                g.engine_us()
            );
            let bad = check("scene", &f, f.rect(), false, |x, y| get(&e, x, y));
            verdict("batched scene against the one drawn blit by blit", bad, 540 * 960);
            let distinct = (0..960).step_by(97).filter(|&y| get(&e, 270, y) != get(&e, 0, 0)).count();
            println!("  ({} of 10 sampled lines differ from the corner: the scene is not blank)", distinct);
        }
        (d, r) => println!("scene: direct {:?}, batched {:?}", d.err(), r.err()),
    }
}

fn report(g: &G2d, name: &str, result: Result<(), g2d::Error>) {
    match result {
        Ok(()) => println!("{}: engine {} us", name, g.engine_us()),
        Err(e) => println!("{}: {:?}", name, e),
    }
}

/// The source pixel a rotation should put at `(x, y)` of a `w × h` destination (`w × h` after
/// the turn), for a source rectangle at `(sx, sy)`.
fn rotated(rotation: Rotation, x: u32, y: u32, w: u32, h: u32) -> (u32, u32) {
    match rotation {
        Rotation::None => (x, y),
        // Clockwise: the source's left column becomes the top row.
        Rotation::Rot90 => (y, w - 1 - x),
        Rotation::Rot180 => (w - 1 - x, h - 1 - y),
        Rotation::Rot270 => (h - 1 - y, x),
        Rotation::FlipX => (w - 1 - x, y),
        Rotation::FlipY => (x, h - 1 - y),
    }
}

fn rotations(g: &G2d, a: &Surface, b: &Surface) {
    let src = Rect::new(64, 32, 200, 120);
    for rotation in
        [Rotation::None, Rotation::Rot90, Rotation::Rot180, Rotation::Rot270, Rotation::FlipX, Rotation::FlipY]
    {
        let (w, h) = if rotation.swaps() { (src.height, src.width) } else { (src.width, src.height) };
        let dst = Rect::new(400, 400, w, h);
        let _ = g.fill(b, b.rect(), 0);
        let blit = Blit { rotation, ..Blit::COPY };
        if let Err(e) = g.blit(Some((a, src)), 0, b, dst, &blit) {
            println!("{:?}: {:?}", rotation, e);
            continue;
        }
        let corners = [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)];
        print!("{:?} ({} us): corners from", rotation, g.engine_us());
        for (x, y) in corners {
            let (sx, sy) = decode(get(b, dst.x + x, dst.y + y));
            print!(" ({},{})", sx as i32 - src.x as i32, sy as i32 - src.y as i32);
        }
        println!();
        let bad = check("rotation", b, dst, true, |x, y| {
            let (sx, sy) = rotated(rotation, x - dst.x, y - dst.y, w, h);
            pattern(src.x + sx, src.y + sy)
        });
        verdict("  rotation", bad, w * h);
    }
}

fn scaling(g: &G2d, a: &Surface, b: &Surface) {
    let cases = [
        (Rect::new(0, 0, 100, 100), Rect::new(0, 0, 300, 300)),
        (Rect::new(0, 0, 300, 300), Rect::new(0, 0, 100, 100)),
    ];
    for (src, dst) in cases {
        let _ = g.fill(b, b.rect(), 0);
        let blit = Blit { scaling: Scaling::Nearest, ..Blit::COPY };
        if let Err(e) = g.blit(Some((a, src)), 0, b, dst, &blit) {
            println!("scale: {:?}", e);
            continue;
        }
        let us = g.engine_us();
        // Two conventions: the pixel's centre, `(x + 0.5) * s`, and its corner, `x * s`.
        let mut centre = 0;
        let mut corner = 0;
        for y in 0..dst.height {
            for x in 0..dst.width {
                let got = decode(get(b, x, y));
                let c = ((2 * x + 1) * src.width / (2 * dst.width), (2 * y + 1) * src.height / (2 * dst.height));
                let k = (x * src.width / dst.width, y * src.height / dst.height);
                centre += (got != c) as u32;
                corner += (got != k) as u32;
            }
        }
        print!("nearest {}x{} to {}x{} ({} us): first row from", src.width, src.height, dst.width, dst.height, us);
        for x in 0..8 {
            print!(" {}", decode(get(b, x, 0)).0);
        }
        println!("; wrong against centres {}, corners {}", centre, corner);
    }
    // Bilinear up, a full screen: the time, and the source's own pixels at the integer steps.
    let src = Rect::new(0, 0, 540, 960);
    let blit = Blit { scaling: Scaling::Bilinear, ..Blit::COPY };
    report(g, "bilinear 540x960 to 1080x1920", g.blit(Some((a, src)), 0, b, b.rect(), &blit));
    print!("  first row:");
    for x in 0..6 {
        print!(" {:06x}", get(b, x, 0) & 0xFF_FFFF);
    }
    println!();
}

/// `a * b / 255`, rounded.
fn mul(a: u32, b: u32) -> u32 {
    (a * b + 127) / 255
}

/// The engine's product as the kernel sets its rounding (`BLEND_ROUND_0`): `((a + 1) b) >> 8`.
fn hw(a: u32, b: u32) -> u32 {
    ((a + 1) * b) >> 8
}

fn channels(p: u32) -> [u32; 4] {
    [p >> 24, (p >> 16) & 0xFF, (p >> 8) & 0xFF, p & 0xFF]
}

/// Largest difference of a channel, and pixels off by more than one.
fn compare(s: &Surface, r: Rect, rgb: bool, expect: impl Fn(u32, u32) -> u32) -> (u32, u32, u32) {
    let mut worst = 0;
    let mut off = 0;
    let mut exact = 0;
    for y in r.y..r.y + r.height {
        for x in r.x..r.x + r.width {
            let got = channels(get(s, x, y));
            let want = channels(expect(x, y));
            let first = if rgb { 1 } else { 0 };
            let d = (first..4).map(|i| got[i].abs_diff(want[i])).max().unwrap_or(0);
            worst = worst.max(d);
            off += (d > 1) as u32;
            exact += (d == 0) as u32;
        }
    }
    (worst, off, exact)
}

fn print_compare(name: &str, us: u64, (worst, off, exact): (u32, u32, u32), pixels: u32) {
    println!(
        "{} ({} us): {} of {} exact, worst {} a channel, {} off by more than 1",
        name, us, exact, pixels, worst, off
    );
}

/// A premultiplied ARGB source: alpha across, red down, green fixed.
fn overlay(x: u32, y: u32) -> u32 {
    let alpha = x;
    let r = mul(alpha, y);
    let g = mul(alpha, 128);
    (alpha << 24) | (r << 16) | (g << 8)
}

fn blending(g: &G2d, a: &Surface, b: &Surface, c: &Surface, d: &Surface) {
    for y in 0..256 {
        for x in 0..256 {
            set(c, x, y, overlay(x, y));
        }
    }
    let base = |x: u32, y: u32| 0x0030_6090 ^ ((x & 0x3F) << 1) ^ ((y & 0x3F) << 9);
    let r = Rect::new(0, 0, 256, 256);

    // Source over.
    for y in 0..256 {
        for x in 0..256 {
            set(b, x, y, base(x, y));
        }
    }
    let result = g.blit(Some((c, r)), 0, b, r, &Blit::op(Op::SrcOver));
    let model = |x: u32, y: u32| {
        let s = channels(overlay(x, y));
        let d = channels(base(x, y));
        let k = 255 - s[0];
        let px = [255, s[1] + hw(k, d[1]), s[2] + hw(k, d[2]), s[3] + hw(k, d[3])];
        (px[0] << 24) | (px[1] << 16) | (px[2] << 8) | px[3]
    };
    match result {
        Ok(()) => print_compare("source over", g.engine_us(), compare(b, r, true, model), 256 * 256),
        Err(e) => println!("source over: {:?}", e),
    }
    for (x, y) in [(0, 0), (128, 128), (255, 255)] {
        println!("  ({},{}) got {:08x} model {:08x}", x, y, get(b, x, y), model(x, y));
    }

    // A copy at global alpha 128: Ga S over nothing read.
    let blit = Blit { global_alpha: 128, ..Blit::COPY };
    let result = g.blit(Some((a, r)), 0, b, r, &blit);
    let model = |x: u32, y: u32| {
        let s = channels(pattern(x, y) | 0xFF00_0000);
        (hw(128, s[1]) << 16) | (hw(128, s[2]) << 8) | hw(128, s[3])
    };
    match result {
        Ok(()) => print_compare("copy at global alpha 128", g.engine_us(), compare(b, r, true, model), 256 * 256),
        Err(e) => println!("global alpha: {:?}", e),
    }

    // A solid colour over: half transparent white, premultiplied.
    for y in 0..256 {
        for x in 0..256 {
            set(b, x, y, base(x, y));
        }
    }
    let color = 0x8080_8080;
    let result = g.blit(None, color, b, r, &Blit::op(Op::SrcOver));
    let model = |x: u32, y: u32| {
        let d = channels(base(x, y));
        (0x80 + hw(127, d[1])) << 16 | (0x80 + hw(127, d[2])) << 8 | (0x80 + hw(127, d[3]))
    };
    match result {
        Ok(()) => print_compare("solid colour over", g.engine_us(), compare(b, r, true, model), 256 * 256),
        Err(e) => println!("solid over: {:?}", e),
    }

    // RGB565 to XRGB8888.
    for y in 0..256 {
        for x in 0..256 {
            set(d, x, y, (y << 8) | x);
        }
    }
    let result = g.blit(Some((d, r)), 0, b, r, &Blit::COPY);
    let expand = |v: u32, bits: u32| (v << (8 - bits)) | (v >> (2 * bits - 8));
    let model = |x: u32, y: u32| {
        let v = (y << 8) | x;
        (expand(v >> 11, 5) << 16) | (expand((v >> 5) & 0x3F, 6) << 8) | expand(v & 0x1F, 5)
    };
    match result {
        Ok(()) => {
            print_compare("RGB565 to XRGB8888, bits repeated", g.engine_us(), compare(b, r, true, model), 256 * 256)
        }
        Err(e) => println!("565: {:?}", e),
    }
    for v in [0x0001u32, 0x0020, 0x0800, 0xFFFF] {
        let (x, y) = (v & 0xFF, v >> 8);
        println!("  565 {:04x} -> {:06x}", v, get(b, x, y) & 0xFF_FFFF);
    }
}

/// A picture on the screen by the engine: bands of fills, the pattern scaled down into a
/// window, the overlay blended on top, rotated copies.
fn picture(g: &G2d, a: &Surface, c: &Surface, mct: &Mct) {
    let Some((window, fb)) = Window::all().find_map(|w| w.framebuffer().map(|fb| (w, fb))) else {
        println!("no 32-bit window scanning out: no picture");
        return;
    };
    dim_screen();
    let screen = Surface {
        base: fb.base,
        width: fb.width,
        height: fb.height,
        stride: fb.stride as u32,
        format: Format::Xrgb8888,
        order: g2d::Order::AxRgb,
    };
    println!("picture into window {} at {:#010x}", window.index(), fb.base);
    let begin = mct.micros();
    let bands = 16;
    for i in 0..bands {
        let h = screen.height / bands;
        let v = i * 255 / (bands - 1);
        let _ = g.fill(&screen, Rect::new(0, i * h, screen.width, h), (v / 3) << 16 | (v / 2) << 8 | v);
    }
    let blit = Blit { scaling: Scaling::Bilinear, ..Blit::COPY };
    let _ = g.blit(Some((a, a.rect())), 0, &screen, Rect::new(90, 120, 540, 960), &blit);
    for (i, rotation) in [Rotation::None, Rotation::Rot90, Rotation::Rot180, Rotation::Rot270].into_iter().enumerate() {
        let blit = Blit { op: Op::SrcOver, rotation, ..Blit::COPY };
        let _ = g.blit(Some((c, c.rect())), 0, &screen, Rect::new(700, 120 + i as u32 * 300, 256, 256), &blit);
    }
    let big = Blit { op: Op::SrcOver, scaling: Scaling::Bilinear, ..Blit::COPY };
    let _ = g.blit(Some((c, c.rect())), 0, &screen, Rect::new(90, 1200, 900, 600), &big);
    println!(
        "picture drawn in {} us: bands, the pattern scaled, the overlay four ways and stretched",
        mct.micros() - begin
    );
}

fn dim_screen() {
    let dsim = Dsim::new();
    let result = s6e8fa0::read_calibration(&dsim).and_then(|calibration| {
        let level = aid::level_for_brightness(BRIGHTNESS);
        Brightness::level(&calibration, level).write(&dsim).map(|()| level)
    });
    match result {
        Ok(level) => println!("panel brightness {} nit", aid::nit(level)),
        Err(error) => println!("panel brightness left as it is: {:?}", error),
    }
}

fn done() -> ! {
    println!("g2d_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
