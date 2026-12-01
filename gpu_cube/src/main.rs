//! G3 of the PowerVR SGX544MP3 (`docs/PLAN.md`): an application of its own on the GPU API
//! (`drivers::gpu`). A cube turning in perspective, lit (diffuse and ambient, by its vertex
//! program) and textured (a tiled texture of 128 × 128 with its mip levels, sampled trilinear),
//! over a background gradient, shown at the vertical sync, triple buffered.
//!
//! Everything but the uniforms is put in GPU memory once: the programs (compiled on the host by
//! `build.rs`), the vertices and indices, the texture. A frame is one draw with its uniforms
//! (the matrix and the model's turn): `Display::present` builds its scene, kicks it, and flips
//! the frame two presents before to the screen at the vertical sync.
//!
//! Every [`REPORT`] frames: the frame rate, how many vertical syncs between flips, flips late or
//! missed, frames rendered into the buffer on screen (none should be). After the first report,
//! the frame on screen is checked: the background's top and bottom lines are its two colours,
//! and the cube is in the middle of the screen.
//!
//! Keys: `r` restart, `d` download mode.

#![no_std]
#![no_main]

use core::f32::consts::TAU;
use core::sync::atomic::{AtomicU32, Ordering};

use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::fimd::Window;
use exynos_5410_rs::drivers::gpu::{Display, Draw, Frame, Gpu, Matrix, Sampling, State, Stats};
use exynos_5410_rs::drivers::mct::{LocalTimer, Mct};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s6e8fa0::{self, Brightness, aid};
use exynos_5410_rs::drivers::sgx_render::{Cull, Depth, Element};
use exynos_5410_rs::drivers::sgx_uk::Blobs;
use exynos_5410_rs::{BootArgs, console, irq, mmu, println, soc};

mod shaders {
    use exynos_5410_rs::drivers::gpu::Code;
    include!(concat!(env!("OUT_DIR"), "/shaders.rs"));
}

exynos_5410_rs::entry!(main);

macro_rules! blob {
    ($name:literal) => {
        include_bytes!(concat!(env!("OUT_DIR"), "/", $name, ".bin"))
    };
}

static BLOBS: Blobs<'static> = Blobs {
    kernel: blob!("pbuKernelProgram"),
    slave: blob!("pbSlaveuKernelProgram"),
    init_prim1: blob!("g_pui32PDSUKERNEL_INIT_PRIM1"),
    init_sec: blob!("g_pui32PDSUKERNEL_INIT_SEC"),
    init_prim2: blob!("g_pui32PDSUKERNEL_INIT_PRIM2"),
    events: blob!("g_pui32PDSUKERNEL_EVENTS"),
    slave_events: blob!("g_pui32PDSSLAVE_UKERNEL_EVENTS"),
    loopback: blob!("g_pui32PDSUKERNEL_LB"),
    vdm_store_use: blob!("pbUSEProgramVDMContextStore"),
    vdm_store_pds: blob!("g_pui32PDSVDMCONTEXT_STORE"),
    ta_restore_use: blob!("pbUSEProgramTAStateRestore"),
    ta_restore_pds: blob!("g_pui32PDSTASTATERESTORE"),
    sa_restore_use: blob!("pbUSEProgramTASARestore"),
    sa_restore_pds: blob!("g_pui32PDSTASARESTORE"),
    clip_vdm: blob!("aui32ClipperBugVDMStream"),
    clip_pds: blob!("aui32ClipperBugPDSProgram"),
    clip_use: blob!("pbuClipperBugUSEProgram"),
};

/// `g_pui32PDSPixelEvent` from `libsrv_um.so`.
static PIXEL_EVENT: &[u8] = blob!("g_pui32PDSPixelEvent");

/// DRAM for the GPU: 64 MiB at 0x58000000, clear of this image (0x40008000), the stock
/// `sec_log` (0x46000000), `uart_boot`'s load address (0x50000000) and the bootloader's
/// framebuffer (0x67000000). The two back buffers take 16.6 MiB, the parameter buffer 4.
const GPU_MEMORY: u32 = 0x5800_0000;
const GPU_MEMORY_SIZE: u32 = 64 << 20;

/// Timer ticks: they wake a `wfi` the GPU's or the display's interrupt should have.
static TICKS: AtomicU32 = AtomicU32::new(0);
const TICK_HZ: u32 = 100;

fn on_tick(_id: u16) {
    LocalTimer::new(0).clear_interrupt();
    TICKS.fetch_add(1, Ordering::Relaxed);
}

/// The panel's brightness: 10 % (25 of 255), to spare the battery.
const BRIGHTNESS: u8 = 25;

/// Frames between two reports: 10 s at 60 a second.
const REPORT: u32 = 600;
/// Frames a turn of the cube about y.
const TURN: u32 = 600;

/// A vertex's words: x, y, z, the normal, u, v.
const STRIDE: u32 = 8;

/// Where they go: the position to pa0..pa2, the normal to pa4..pa6, u, v to pa8, pa9.
const LAYOUT: [Element; 3] = [
    Element { offset: 0, size: 3, register: 0 },
    Element { offset: 3, size: 3, register: 4 },
    Element { offset: 6, size: 2, register: 8 },
];

/// The varying the pixel program takes: u, v and the light.
const VARYINGS: [u8; 1] = [3];

/// The faces, each by its normal and two edges (u and v across it), so that its corners,
/// centre ± u ± v, go counterclockwise seen from outside.
const FACES: [([f32; 3], [f32; 3], [f32; 3]); 6] = [
    ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ([0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ([1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
    ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
    ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]),
    ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
];

/// The cube's 24 vertices, four a face (its own normal and texture coordinates), in
/// [`LAYOUT`]: corners (−u − v, + u − v, + u + v, − u + v), the texture's top on + v.
fn vertices() -> [u32; 24 * STRIDE as usize] {
    let mut words = [0; 24 * STRIDE as usize];
    for (f, (n, u, v)) in FACES.iter().enumerate() {
        for (k, (su, sv)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].into_iter().enumerate() {
            let p: [f32; 3] = core::array::from_fn(|i| n[i] + su * u[i] + sv * v[i]);
            let (tu, tv) = ((su + 1.0) / 2.0, (1.0 - sv) / 2.0);
            let at = (4 * f + k) * STRIDE as usize;
            let vertex = [p[0], p[1], p[2], n[0], n[1], n[2], tu, tv];
            for (w, x) in words[at..at + STRIDE as usize].iter_mut().zip(vertex) {
                *w = x.to_bits();
            }
        }
    }
    words
}

/// Two triangles a face, (a, b, c) and (a, c, d) of its four.
fn indices() -> [u16; 36] {
    core::array::from_fn(|k| 4 * (k / 6) as u16 + [0, 1, 2, 0, 2, 3][k % 6])
}

/// A colour packed as a texture's texel: red in byte 0, opaque.
const fn rgb(r: u32, g: u32, b: u32) -> u32 {
    0xFF00_0000 | b << 16 | g << 8 | r
}

/// The face texture's texel (`x`, `y`): 4 × 4 tiles of 32 texels, each a colour of its own
/// shaded from its top to its bottom, between grout lines 3 texels wide.
fn tile_texel(x: u32, y: u32) -> u32 {
    const COLOURS: [(u32, u32, u32); 4] = [(220, 120, 60), (240, 200, 90), (90, 160, 210), (200, 80, 110)];
    let (cx, cy, ix, iy) = (x / 32, y / 32, x % 32, y % 32);
    if ix < 3 || iy < 3 {
        return rgb(40, 36, 34);
    }
    let (r, g, b) = COLOURS[((cx + 3 * cy + cx * cy) % 4) as usize];
    // 100 % at the tile's top to 70 % at its bottom.
    let shade = |c: u32| c * (100 - 30 * (iy - 3) / 28) / 100;
    rgb(shade(r), shade(g), shade(b))
}

/// The background's colours, top and bottom (the framebuffer's 0x00RRGGBB).
const SKY_TOP: (u32, u32, u32) = (10, 20, 50);
const SKY_BOTTOM: (u32, u32, u32) = (40, 12, 44);

/// The direction towards the light, (0.3, 0.6, 0.75) normalised, times 0.8, the diffuse light's
/// strength; the ambient light, 0.25.
const LIGHT: [f32; 3] = [0.239_045_7, 0.478_091_4, 0.597_614_3];
const AMBIENT: f32 = 0.25;

/// The vertex program's uniforms for frame `n`: the matrix to clip space, the model's turn by
/// columns, the light, the ambient light.
fn uniforms(n: u32, aspect: f32) -> [u32; 33] {
    let a = (n % TURN) as f32 * TAU / TURN as f32;
    let turn = Matrix::rotate_y(a).mul(&Matrix::rotate_x(0.45 + 0.3 * sin_of(a)));
    let model = Matrix::translate(0.0, 0.0, -5.0).mul(&turn);
    let matrix = Matrix::perspective(1.2, aspect, 1.0, 10.0).mul(&model);
    let mut u = [0; 33];
    u[..16].copy_from_slice(&matrix.uniforms());
    for j in 0..3 {
        for i in 0..3 {
            u[16 + 4 * j + i] = turn.0[4 * j + i].to_bits();
        }
    }
    for i in 0..3 {
        u[28 + i] = LIGHT[i].to_bits();
    }
    u[32] = AMBIENT.to_bits();
    u
}

fn sin_of(a: f32) -> f32 {
    exynos_5410_rs::drivers::gpu::sin_cos(a).0
}

fn main(_args: BootArgs) -> ! {
    mmu::enable();
    Mct::new().start();
    println!("\n=== gpu_cube ===");

    let Some((window, fb)) = Window::all().find_map(|w| w.framebuffer().map(|fb| (w, fb))) else {
        println!("no 32-bit window scanning out: the bootloader's display is off");
        done()
    };
    println!("framebuffer: window {} at {:#010x}, {}x{}", window.index(), fb.base, fb.width, fb.height);
    dim_screen();

    irq::init();
    irq::register(soc::MCT_LOCAL0_IRQ, on_tick);
    LocalTimer::new(0).start_periodic(soc::MCT_CLOCK_HZ / TICK_HZ);
    irq::enable();

    let mct = Mct::new();
    let begin = mct.micros();
    let mut gpu = match Gpu::start(&BLOBS, PIXEL_EVENT, GPU_MEMORY, GPU_MEMORY_SIZE) {
        Ok(gpu) => gpu,
        Err(error) => {
            println!("GPU: {:?}", error);
            if error == exynos_5410_rs::drivers::gpu::Error::Firmware {
                println!("firmware/sgx/ is missing or another build: run tools/sgx_blobs.py, rebuild");
            }
            done()
        }
    };
    println!("GPU started in {} us", mct.micros() - begin);

    let begin = mct.micros();
    let set_up = (|| {
        let program = gpu.program(shaders::VERTEX, shaders::PIXEL, &VARYINGS, None)?;
        let vertices = gpu.vertices(&vertices(), STRIDE)?;
        let indices = gpu.indices(&indices())?;
        let texture = gpu.texture(128, 128, Sampling::TRILINEAR, tile_texel)?;
        let (t, b) = (SKY_TOP, SKY_BOTTOM);
        let sky = gpu.texture(2, 2, Sampling::BILINEAR_CLAMPED, |_, y| {
            if y == 0 { rgb(t.0, t.1, t.2) } else { rgb(b.0, b.1, b.2) }
        })?;
        let display = Display::new(&mut gpu, window, &fb, &sky)?;
        Ok::<_, exynos_5410_rs::drivers::gpu::Error>((program, vertices, indices, texture, display))
    })();
    let (program, vertices, indices, texture, mut display) = match set_up {
        Ok(all) => all,
        Err(error) => {
            println!("setting up: {:?}", error);
            done()
        }
    };
    println!(
        "set up in {} ms: programs of {} and {} instructions, 24 vertices, 36 indices, texture 128x128 with 8 levels; {} KiB of GPU memory",
        (mct.micros() - begin) / 1000,
        shaders::VERTEX.words.len() / 2,
        shaders::PIXEL.words.len() / 2,
        gpu.used() / 1024
    );

    let aspect = display.width() as f32 / display.height() as f32;
    let state = State { viewport: display.viewport(), depth: Depth::LESS, cull: Cull::Clockwise };
    let textures = [texture];
    let uart = console::uart();
    let mut last = Stats::default();
    let mut since = mct.micros();
    let mut n = 0u32;
    loop {
        let uniforms = uniforms(n, aspect);
        let mut frame = Frame::new();
        let draw = Draw {
            program: &program,
            layout: &LAYOUT,
            vertices: &vertices,
            indices: &indices,
            uniforms: &uniforms,
            textures: &textures,
            pixel_uniforms: &[],
            state,
        };
        let presented = frame.draw(draw).and_then(|()| display.present(&gpu, &frame));
        if let Err(error) = presented {
            println!("frame {}: {:?}", n, error);
            done()
        }
        n += 1;

        if n.is_multiple_of(REPORT) {
            let now = mct.micros();
            report(n, &display.stats(), &last, now - since, gpu.interrupts());
            if n == REPORT {
                if let Err(error) = display.finish() {
                    println!("finishing: {:?}", error);
                    done()
                }
                check(&display);
            }
            last = display.stats();
            since = mct.micros();
        }
        match uart.try_read_byte() {
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}

/// The frames since the last report: `now` − `last` over `us`.
fn report(n: u32, now: &Stats, last: &Stats, us: u64, interrupts: u32) {
    let shown = (now.shown - last.shown) as u64;
    let r: [u32; 4] = core::array::from_fn(|i| now.refreshes[i] - last.refreshes[i]);
    println!(
        "frame {}: {} shown in {} ms, {}.{} a second; vertical syncs between flips: 1 {} times, 2 {}, 3 or more {}; late {}, missed {}, into the buffer on screen {}, kicked beside a render {}; built in {} us each; {} GPU interrupts",
        n,
        shown,
        us / 1000,
        shown * 1_000_000 / us.max(1),
        shown * 10_000_000 / us.max(1) % 10,
        r[1],
        r[2],
        r[3],
        now.late - last.late,
        now.missed - last.missed,
        now.on_screen - last.on_screen,
        now.overlapped - last.overlapped,
        (now.build_us - last.build_us) / shown.max(1),
        interrupts
    );
}

/// The frame on screen: the background's first and last lines its two colours (the texture
/// clamped at its edges), and where the cube is: the pixels unlike their line's first one (the
/// background is the same across a line), their bounding box centred on the screen.
fn check(display: &Display) {
    let Some(buffer) = display.shown_buffer() else {
        println!("check: no frame shown");
        return;
    };
    let (w, h) = (display.width(), display.height());
    // The buffer is the framebuffer's layout: a line every 4 × width bytes (the bootloader's
    // stride for this panel).
    let stride = buffer.size / h;
    mmu::invalidate_dcache_range(buffer.pa as usize, buffer.size as usize);
    // SAFETY: inside the buffer, which no render writes once `finish` returned.
    let pixel =
        |x: u32, y: u32| unsafe { ((buffer.pa + y * stride + 4 * x) as *const u32).read_volatile() } & 0xFF_FFFF;
    let xrgb = |(r, g, b): (u32, u32, u32)| r << 16 | g << 8 | b;
    let lines_ok = (0..w).all(|x| pixel(x, 0) == xrgb(SKY_TOP) && pixel(x, h - 1) == xrgb(SKY_BOTTOM));
    let (mut count, mut left, mut right, mut top, mut bottom) = (0u32, w, 0, h, 0);
    for y in 0..h {
        let background = pixel(0, y);
        for x in 1..w {
            if pixel(x, y) != background {
                count += 1;
                (left, right, top, bottom) = (left.min(x), right.max(x), top.min(y), bottom.max(y));
            }
        }
    }
    let centred = count > 0 && (left + right).abs_diff(w) <= w / 10 && (top + bottom).abs_diff(h) <= h / 10;
    println!(
        "check (into {:#010x}): background lines {:#08x} and {:#08x}: {}; the cube {} pixels in x {}..{}, y {}..{}: {}",
        buffer.pa,
        pixel(0, 0),
        pixel(0, h - 1),
        if lines_ok { "right" } else { "WRONG" },
        count,
        left,
        right,
        top,
        bottom,
        if centred { "centred" } else { "NOT centred" }
    );
    println!("gpu_cube checked: {}", if lines_ok && centred { "pass" } else { "FAIL" });
}

/// Sets the panel the bootloader left on to [`BRIGHTNESS`], with its own calibration.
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
    println!("gpu_cube stopped. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
