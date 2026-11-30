//! Phase G2 of the PowerVR SGX544MP3 (`docs/PLAN.md`): a first render, a TA kick and the 3D
//! pass after it (`drivers::sgx_render`, `docs/gpu-render.md`).
//!
//! 1. The GPU woken and the microkernel started as in `gpu_uk_test`, with a render context
//!    (per-context parameter buffer, TA CCB) and a render target of the screen's size in the
//!    same GPU memory.
//! 2. The scene is empty but for the ISP background object: the TA runs a VDM control stream
//!    that only updates state and terminates, then the 3D pass draws the background object
//!    on every tile. Its pixel program takes each pixel from a source surface through the TAG
//!    (the texture unit), and the end-of-tile program writes the tile through the PBE into the
//!    framebuffer the bootloader left on the screen.
//! 3. The source holds a pattern drawn by the CPU, and the framebuffer is cleared to magenta
//!    first: if the pattern appears on the screen, the GPU rendered. The microkernel writes a
//!    status word at the end of the TA and of the render; the framebuffer is compared with the
//!    source afterwards. Measured: every pixel, both renders, about 6 ms from the kick.
//!
//! It renders twice, once into each RT data.
//! 4. Then a triangle over the copied source (`CORNERS`), drawn as `libGLESv2` draws: an MTE
//!    state block, the vertex program, a VDM primitive block. Three times: flat with the
//!    positions in pixels (the clear's primitive), Gouraud in pixels, and Gouraud through a
//!    viewport (`VIEWPORT`, smaller than the screen) from normalised device coordinates that
//!    land on the same pixels. Pixels well inside must have changed, pixels well outside must
//!    still be the source's; with Gouraud each corner has its vertex's colour and the centre
//!    a third of each.
//!
//! Keys afterwards: `k` kick the copy again, `t` the triangles again (each into a cleared
//! framebuffer), `r` restart, `d` download mode.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use exynos_5410_rs::drivers::fimd::Window;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sgx::{self, BifFault};
use exynos_5410_rs::drivers::sgx_mem::{self, Buffer, Memory};
use exynos_5410_rs::drivers::sgx_mmu::{self, GENERAL_HEAP, Mmu};
use exynos_5410_rs::drivers::sgx_render::{
    self, RenderContext, RenderTarget, Scene, Shading, Status, Surface, Triangle, Vertex, Viewport,
};
use exynos_5410_rs::drivers::sgx_uk::{self, Blobs, Microkernel};
use exynos_5410_rs::{BootArgs, console, irq, mmu, print, println, soc};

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

/// DRAM for the GPU: 16 MiB at 0x58000000, clear of this image (0x40008000, 4 MiB), the stock
/// `sec_log` (0x46000000), `uart_boot`'s load address (0x50000000) and the bootloader's
/// framebuffer (0x67000000). The source surface alone takes 8 MiB.
const GPU_MEMORY: u32 = 0x5800_0000;
const GPU_MEMORY_SIZE: u32 = 16 << 20;

/// GPU interrupts taken, the events of the last one, and those with nothing to clear.
static GPU_IRQS: AtomicU32 = AtomicU32::new(0);
static GPU_EVENTS: AtomicU32 = AtomicU32::new(0);
static GPU_IRQS_EMPTY: AtomicU32 = AtomicU32::new(0);

fn on_gpu(_id: u16) {
    // SAFETY: registered after init script part 1, with the GPU powered.
    match unsafe { sgx::acknowledge_interrupt() } {
        Some(events) => {
            GPU_IRQS.fetch_add(1, Ordering::Relaxed);
            GPU_EVENTS.store(events, Ordering::Relaxed);
        }
        None => {
            GPU_IRQS_EMPTY.fetch_add(1, Ordering::Relaxed);
            irq::unregister(soc::SGX_IRQ);
        }
    }
}

/// The values the microkernel is asked to write at the end of the TA and of the render.
const TA_DONE: u32 = 0x7A00_0001;
const RENDER_DONE: u32 = 0x3D00_0001;

/// The source pattern: red across, green down, blue squares of 64 pixels.
fn pattern(x: u32, y: u32, width: u32, height: u32) -> u32 {
    let r = x * 255 / width;
    let g = y * 255 / height;
    let b = if (x ^ y) & 0x40 != 0 { 0xFF } else { 0x20 };
    r << 16 | g << 8 | b
}

/// The triangle's corners in pixels, and their colours: red, green, blue (byte 0 is red).
const CORNERS: [(f32, f32, u32); 3] = [(540.0, 400.0, 0xFF00_00FF), (950.0, 1450.0, 0xFF00_FF00), (130.0, 1450.0, 0xFFFF_0000)];

/// The viewport of the third triangle: not the whole screen, so that the transform shows.
const VIEWPORT: Viewport = Viewport { x: 100.0, y: 300.0, width: 880.0, height: 1200.0, near: 0.0, far: 1.0 };

/// The triangles drawn, and what each is called.
const TRIANGLES: [(&str, Shading, bool); 3] =
    [("flat, pixels", Shading::Flat, false), ("Gouraud, pixels", Shading::Gouraud, false), ("Gouraud, viewport", Shading::Gouraud, true)];

/// The [`CORNERS`] as a triangle: in pixels, or in normalised device coordinates through
/// [`VIEWPORT`].
fn triangle(shading: Shading, viewport: bool) -> Triangle {
    let vertices = CORNERS.map(|(x, y, colour)| {
        if viewport {
            let (x, y) = VIEWPORT.from_pixels(x, y);
            Vertex { x, y, z: 0.0, colour }
        } else {
            Vertex { x, y, z: 0.5, colour }
        }
    });
    Triangle { vertices, shading, viewport: viewport.then_some(VIEWPORT) }
}

struct Gpu {
    uk: Microkernel,
    context: RenderContext,
    target: RenderTarget,
    scene: Scene,
    triangles: [Scene; 3],
    status: Buffer,
    source: Buffer,
    destination: Buffer,
    surface: Surface,
}

fn main(_args: BootArgs) -> ! {
    Mct::new().start();
    println!("\n=== gpu_render_test ===");

    let mut missing = false;
    for (name, size, ok) in BLOBS.check() {
        if !ok {
            println!("  {}: {} bytes, not the documented build's", name, size);
            missing = true;
        }
    }
    if PIXEL_EVENT.len() != sgx_render::PIXEL_EVENT_SIZE {
        println!("  g_pui32PDSPixelEvent: {} bytes", PIXEL_EVENT.len());
        missing = true;
    }
    if missing {
        println!("firmware/sgx/ is missing or another build: run tools/sgx_blobs.py on libsrv_init.so and libsrv_um.so, rebuild");
        done(None)
    }

    let Some((window, fb)) = Window::all().find_map(|w| w.framebuffer().map(|fb| (w, fb))) else {
        println!("no 32-bit window scanning out: the bootloader's display is off");
        done(None)
    };
    println!(
        "framebuffer: window {} at {:#010x}, {}x{}, stride {}",
        window.index(),
        fb.base,
        fb.width,
        fb.height,
        fb.stride
    );

    if let Err(error) = sgx::start_vpll() {
        println!("VPLL: {:?}", error);
        done(None)
    }
    sgx::clocks_on();
    if let Err(error) = sgx::power_on() {
        println!("G3D power domain: {:?}", error);
        done(None)
    }
    sgx::init_part1();
    sgx::reset();
    println!("GPU on at {} Hz, reset", sgx::core_clock_hz());

    let pages = sgx_mmu::take_pages().expect("pages taken");
    let (directory, tables) = pages.split_first_mut().expect("pages");
    let mmu = Mmu::new(directory, tables);
    let mut memory = match Memory::new(mmu, GPU_MEMORY, GPU_MEMORY_SIZE) {
        Ok(memory) => memory,
        Err(error) => {
            println!("GPU memory: {:?}", error);
            done(None)
        }
    };
    let gpu = match build(&mut memory, &fb) {
        Ok(gpu) => gpu,
        Err(error) => {
            println!("building: {}", error);
            done(None)
        }
    };
    memory.mmu().sync();
    println!(
        "built: {} KiB of GPU memory at {:#010x}, {} page tables",
        memory.used() / 1024,
        GPU_MEMORY,
        memory.mmu().tables_used()
    );
    println!(
        "  render context {:#010x}, TA CCB {:#010x}, PB {:#010x} ({} pages), EVM {:#010x}",
        gpu.context.hw.va, gpu.context.ta_ccb.va, gpu.context.parameters.va, gpu.context.pb_pages, gpu.context.evm.va
    );
    let t = &gpu.target.tiling;
    println!(
        "  target {}x{}: macro tiles {}x{} tiles, stride {}, last tile {},{}; RT data set {:#010x}, details {:#010x}",
        gpu.target.width,
        gpu.target.height,
        t.mtile_x,
        t.mtile_y,
        t.mtile_stride,
        t.screen_x_max,
        t.screen_y_max,
        gpu.target.rt_data_set.va,
        gpu.target.details.va
    );
    println!(
        "  VDM stream {:#010x}, pixel event {:#010x}, background {:#010x}, spec object {:#010x} {:#010x} {:#010x}",
        gpu.scene.vdm.va,
        gpu.scene.pixel_event.va,
        gpu.scene.background.va,
        gpu.scene.spec_object[0],
        gpu.scene.spec_object[1],
        gpu.scene.spec_object[2]
    );
    println!("  source {:#010x}, destination {:#010x} (physical {:#010x})", gpu.source.va, gpu.destination.va, gpu.destination.pa);
    sgx::set_directory(memory.mmu().directory_address());

    irq::init();
    irq::register(soc::SGX_IRQ, on_gpu);
    irq::enable();

    let mct = Mct::new();
    let begin = mct.micros();
    sgx_uk::start(&gpu.uk);
    while gpu.uk.init_status() & sgx_uk::INIT_COMPLETE == 0 {
        if mct.micros() - begin > 1_000_000 {
            println!("the microkernel did not initialise in 1 s");
            report(&gpu);
            done(Some(&gpu))
        }
    }
    println!("microkernel initialised after {} us", mct.micros() - begin);
    match gpu.uk.misc_info(100_000) {
        Some(f) => println!("  GETMISCINFO: core {:#010x} revision {:#010x}, build options {:#010x}", f.core_id, f.core_rev, f.build_options),
        None => println!("  GETMISCINFO: no answer"),
    }

    render(&gpu, None);
    println!("\nagain, into the other RT data:");
    render(&gpu, None);
    triangles(&gpu);
    done(Some(&gpu))
}

/// Everything in GPU memory: the microkernel, the context, the target, the scene, the
/// surfaces.
fn build(memory: &mut Memory, fb: &exynos_5410_rs::drivers::fimd::Framebuffer) -> Result<Gpu, &'static str> {
    let uk = sgx_uk::load(memory, &BLOBS).map_err(|_| "microkernel")?;
    let context = sgx_render::create_context(memory, sgx_render::PB_SIZE).map_err(|_| "render context")?;
    let length = (fb.stride * fb.height as usize) as u32;
    // Cache consistent: the GPU's system level cache is bypassed for these (`BYP_CC`), so what
    // the GPU writes reaches DRAM without an SLC flush.
    let destination = memory.map_physical(GENERAL_HEAP, fb.base as u32, length, sgx_mem::CONSISTENT).map_err(|_| "framebuffer")?;
    let source = memory.alloc(GENERAL_HEAP, length, 0x1000, sgx_mem::PLAIN).map_err(|_| "source")?;
    let target = sgx_render::create_target(memory, &context, fb.width, fb.height).map_err(|_| "render target")?;
    let surface = Surface { va: destination.va, width: fb.width, height: fb.height, stride: fb.stride as u32 };
    let source_surface = Surface { va: source.va, ..surface };
    let scene = Scene::new(memory, &target, &source_surface, &surface, PIXEL_EVENT, None).map_err(|_| "scene")?;
    let mut triangles = [None, None, None];
    for (slot, &(_, shading, viewport)) in triangles.iter_mut().zip(TRIANGLES.iter()) {
        let t = triangle(shading, viewport);
        *slot = Some(Scene::new(memory, &target, &source_surface, &surface, PIXEL_EVENT, Some(&t)).map_err(|_| "triangle scene")?);
    }
    let triangles = triangles.map(|scene| scene.expect("built"));
    let status = memory.alloc(GENERAL_HEAP, 16, 0x10, sgx_mem::CONSISTENT).map_err(|_| "status")?;
    Ok(Gpu { uk, context, target, scene, triangles, status, source, destination, surface })
}

/// What the framebuffer is cleared to before a render: magenta, which the pattern never has.
const CLEAR: u32 = 0x00FF_00FF;

/// Each of the [`TRIANGLES`] in turn.
fn triangles(gpu: &Gpu) {
    for (i, (name, _, _)) in TRIANGLES.iter().enumerate() {
        println!("\nthe triangle, {}:", name);
        render(gpu, Some(i));
    }
}

/// Draws the pattern into the source, clears the framebuffer to [`CLEAR`], kicks the copy
/// (or triangle scene `triangle`), waits for the status words, compares.
fn render(gpu: &Gpu, triangle: Option<usize>) {
    let scene = match triangle {
        Some(i) => &gpu.triangles[i],
        None => &gpu.scene,
    };
    let mct = Mct::new();
    let s = &gpu.surface;
    let begin = mct.micros();
    // Through the cached view, then cleaned out to DRAM: much faster than word by word
    // through the uncached one.
    for y in 0..s.height {
        let line = (gpu.source.pa + y * s.stride) as *mut u32;
        for x in 0..s.width {
            // SAFETY: inside the source buffer, which is GPU memory only this code writes.
            unsafe { line.add(x as usize).write_volatile(pattern(x, y, s.width, s.height)) };
        }
    }
    mmu::clean_dcache_range(gpu.source.pa as usize, gpu.source.size as usize);
    for y in 0..s.height {
        let line = (gpu.destination.pa + y * s.stride) as *mut u32;
        for x in 0..s.width {
            // SAFETY: inside the framebuffer, which no Rust object occupies.
            unsafe { line.add(x as usize).write_volatile(CLEAR) };
        }
    }
    mmu::flush_dcache_range(gpu.destination.pa as usize, gpu.destination.size as usize);
    println!("\nsource drawn, framebuffer cleared in {} ms", (mct.micros() - begin) / 1000);
    gpu.status.write(0, 0);
    gpu.status.write(4, 0);

    let status = Status { ta: (gpu.status.va, TA_DONE), render: (gpu.status.va + 4, RENDER_DONE) };
    let begin = mct.micros();
    let kicked = match sgx_render::kick(&gpu.uk, &gpu.context, &gpu.target, scene, status) {
        Ok(kicked) => kicked,
        Err(error) => {
            println!("kick: {:?}", error);
            return;
        }
    };
    println!(
        "kicked: TA CCB offset {:#x}, flags {:#x}, render flags {:#x}, RT data {}",
        kicked.offset, kicked.flags, kicked.render_flags, kicked.rt_data
    );
    let (mut ta_at, mut render_at) = (None, None);
    loop {
        let elapsed = mct.micros() - begin;
        if ta_at.is_none() && gpu.status.read(0) == TA_DONE {
            ta_at = Some(elapsed);
        }
        if gpu.status.read(4) == RENDER_DONE {
            render_at = Some(elapsed);
            break;
        }
        if elapsed > 2_000_000 {
            break;
        }
    }
    match ta_at {
        Some(us) => println!("  TA done after {} us", us),
        None => println!("  no TA status in 2 s (word {:#010x})", gpu.status.read(0)),
    }
    match render_at {
        Some(us) => println!("  render done after {} us", us),
        None => println!("  no render status in 2 s (word {:#010x})", gpu.status.read(4)),
    }
    mct.delay_us(10_000);
    // What the TA left: the first region headers of each core, the tail pointers.
    let t = &gpu.target;
    for core in 0..3 {
        let r = &t.regions[kicked.rt_data][core];
        let nonzero = (0..r.size).step_by(4).filter(|&o| r.read(o) != 0).count();
        println!(
            "  core {} region headers: {:#010x} {:#010x} {:#010x} ..., {} words not 0; tail pointers {} words not 0",
            core,
            r.read(0),
            r.read(4),
            r.read(8),
            nonzero,
            (0..t.tails[core].size).step_by(4).filter(|&o| t.tails[core].read(o) != 0).count()
        );
    }
    print!("  special object:");
    for i in 0..17 {
        print!(" {:08x}", t.special.read(4 * i));
    }
    println!();
    match triangle {
        Some(i) => compare_triangle(gpu, TRIANGLES[i].1),
        None => compare(gpu),
    }
    report(gpu);
}

/// How far (`x`, `y`) lies inside the [`CORNERS`], in pixels: the smallest distance to the
/// three edges, negative outside.
fn inside(x: f32, y: f32) -> f32 {
    let t = &CORNERS;
    let mut least = f32::MAX;
    // Signed area, for the winding.
    let area = (t[1].0 - t[0].0) * (t[2].1 - t[0].1) - (t[2].0 - t[0].0) * (t[1].1 - t[0].1);
    for i in 0..3 {
        let (a, b) = (&t[i], &t[(i + 1) % 3]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let length = libm_sqrt(dx * dx + dy * dy);
        let mut d = (dx * (y - a.1) - dy * (x - a.0)) / length;
        if area < 0.0 {
            d = -d;
        }
        least = least.min(d);
    }
    least
}

/// A square root without `std` (Newton's method; enough for edge lengths).
fn libm_sqrt(v: f32) -> f32 {
    let mut r = if v > 1.0 { v } else { 1.0 };
    for _ in 0..20 {
        r = 0.5 * (r + v / r);
    }
    r
}

/// The colour expected at (`x`, `y`) inside the [`CORNERS`]: the first corner's when flat, the
/// three blended by barycentric weight with Gouraud. As the framebuffer holds it, 0xRRGGBB.
fn expected(x: f32, y: f32, shading: Shading) -> u32 {
    let t = &CORNERS;
    let rgb = |c: u32| [c & 0xFF, (c >> 8) & 0xFF, (c >> 16) & 0xFF].map(|v| v as f32);
    let weights = match shading {
        Shading::Flat => [1.0, 0.0, 0.0],
        Shading::Gouraud => {
            let area = (t[1].0 - t[0].0) * (t[2].1 - t[0].1) - (t[2].0 - t[0].0) * (t[1].1 - t[0].1);
            let w1 = ((x - t[0].0) * (t[2].1 - t[0].1) - (t[2].0 - t[0].0) * (y - t[0].1)) / area;
            let w2 = ((t[1].0 - t[0].0) * (y - t[0].1) - (x - t[0].0) * (t[1].1 - t[0].1)) / area;
            [1.0 - w1 - w2, w1, w2]
        }
    };
    let mut out = [0.0f32; 3];
    for (corner, w) in t.iter().zip(weights) {
        for (o, c) in out.iter_mut().zip(rgb(corner.2)) {
            *o += w * c;
        }
    }
    let [r, g, b] = out.map(|v| (v + 0.5).clamp(0.0, 255.0) as u32);
    r << 16 | g << 8 | b
}

/// The largest difference of one channel between two 0xRRGGBB colours.
fn channel_error(a: u32, b: u32) -> u32 {
    (0..3).map(|i| (((a >> (8 * i)) & 0xFF) as i32 - ((b >> (8 * i)) & 0xFF) as i32).unsigned_abs()).max().unwrap_or(0)
}

/// The framebuffer after a triangle scene: pixels more than 2 pixels inside the triangle
/// should differ from the source, those more than 2 outside should not; inside, each pixel
/// against the colour flat or Gouraud shading gives it; and the colours at its corners and
/// centre.
fn compare_triangle(gpu: &Gpu, shading: Shading) {
    let s = &gpu.surface;
    let (mut inner, mut inner_changed, mut outer, mut outer_same, mut edge) = (0u32, 0u32, 0u32, 0u32, 0u32);
    let (mut close, mut worst) = (0u32, 0u32);
    let mut shown = 0;
    for y in 0..s.height {
        for x in 0..s.width {
            let offset = y * s.stride + 4 * x;
            let got = gpu.destination.read(offset) & 0x00FF_FFFF;
            let want = gpu.source.read(offset) & 0x00FF_FFFF;
            let d = inside(x as f32 + 0.5, y as f32 + 0.5);
            if d > 2.0 {
                inner += 1;
                if got != want {
                    inner_changed += 1;
                }
                let error = channel_error(got, expected(x as f32 + 0.5, y as f32 + 0.5, shading));
                if error <= 2 {
                    close += 1;
                }
                worst = worst.max(error);
            } else if d < -2.0 {
                outer += 1;
                if got == want {
                    outer_same += 1;
                } else if shown < 6 {
                    println!("  outside ({}, {}): {:#08x}, source {:#08x}", x, y, got, want);
                    shown += 1;
                }
            } else {
                edge += 1;
            }
        }
    }
    println!(
        "triangle: {} of {} pixels inside drawn, {} of {} outside the source's, {} on the edges",
        inner_changed, inner, outer_same, outer, edge
    );
    println!("  colour ({:?}): {} of {} inside within 2 of the expected value in each channel, worst {}", shading, close, inner, worst);
    let t = &CORNERS;
    let cx = (t[0].0 + t[1].0 + t[2].0) / 3.0;
    let cy = (t[0].1 + t[1].1 + t[2].1) / 3.0;
    let at = |x: f32, y: f32| gpu.destination.read(y as u32 * s.stride + 4 * x as u32) & 0x00FF_FFFF;
    for (i, v) in t.iter().enumerate() {
        // A little way from the corner towards the centre.
        let (x, y) = (v.0 + (cx - v.0) * 0.05, v.1 + (cy - v.1) * 0.05);
        println!(
            "  near vertex {} (colour {:#010x}) at ({}, {}): {:#08x}, expected {:#08x}",
            i,
            v.2,
            x as u32,
            y as u32,
            at(x, y),
            expected(x, y, shading)
        );
    }
    println!("  centre ({}, {}): {:#08x}, expected {:#08x}", cx as u32, cy as u32, at(cx, cy), expected(cx, cy, shading));
}

/// The framebuffer against the source: every pixel, and the first few that differ.
fn compare(gpu: &Gpu) {
    let s = &gpu.surface;
    let mut same = 0u32;
    let mut black = 0u32;
    let mut untouched = 0u32;
    let mut shown = 0;
    for y in 0..s.height {
        for x in 0..s.width {
            let offset = y * s.stride + 4 * x;
            let got = gpu.destination.read(offset) & 0x00FF_FFFF;
            let want = gpu.source.read(offset) & 0x00FF_FFFF;
            if got == want {
                same += 1;
            } else {
                if got == 0 {
                    black += 1;
                } else if got == CLEAR {
                    untouched += 1;
                }
                if shown < 6 {
                    println!("  ({}, {}): {:#08x}, source {:#08x}", x, y, got, want);
                    shown += 1;
                }
            }
        }
    }
    let total = s.width * s.height;
    println!("framebuffer: {} of {} pixels as the source, {} untouched, {} black", same, total, untouched, black);
}

fn report(gpu: &Gpu) {
    let uk = &gpu.uk;
    println!(
        "interrupts: {} taken (last events {:#010x}), {} unclearable; the microkernel counts {}, flags {:#x}, assert {:#x}",
        GPU_IRQS.load(Ordering::Relaxed),
        GPU_EVENTS.load(Ordering::Relaxed),
        GPU_IRQS_EMPTY.load(Ordering::Relaxed),
        uk.interrupt_count(),
        uk.interrupt_flags(),
        uk.assert_fail()
    );
    let (write, read) = uk.ccb_offsets();
    println!(
        "kernel CCB {}/{}; TA CCB {:#x}/{:#x}; render context TACount {}, complete count {}, common status {:#x} {:#x}",
        write,
        read,
        gpu.context.ta_ccb_ctl.read(0),
        gpu.context.ta_ccb_ctl.read(4),
        gpu.context.hw.read(0x14),
        gpu.target.complete_count(),
        gpu.target.common_status(0),
        gpu.target.common_status(1)
    );
    println!(
        "PB: free list HT {:#010x}, alloc pages {}; render details: render flags {:#x}, TE state {:#x} {:#x} {:#x}",
        gpu.context.pb_desc.read(0x18),
        gpu.context.pb_desc.read(0x14),
        gpu.target.details.read(0x108),
        gpu.target.details.read(0x14C),
        gpu.target.details.read(0x150),
        gpu.target.details.read(0x154)
    );
    for (name, core) in [("master", None), ("core 0", Some(0)), ("core 1", Some(1)), ("core 2", Some(2))] {
        if let Some(fault) = BifFault::read(core)
            && (fault.int_stat != 0 || fault.fault != 0)
        {
            println!(
                "BIF {}: INT_STAT {:#010x} (requestors {:#06x}, type {}), FAULT {:#010x}",
                name,
                fault.int_stat,
                fault.requestors(),
                fault.fault_type(),
                fault.fault
            );
        }
    }
    for core in 0..sgx::CORES {
        let r = |reg| sgx::read(sgx::core_reg(reg, core)).unwrap_or(0);
        println!(
            "core {}: EVENT_STATUS {:#010x} STATUS2 {:#010x}, 0x4e4 {:#010x}, 0xa74 {:#010x}",
            core,
            r(sgx::EVENT_STATUS),
            r(sgx::EVENT_STATUS2),
            r(0x4E4),
            r(0xA74)
        );
    }
}

fn done(gpu: Option<&Gpu>) -> ! {
    println!("gpu_render_test done. Keys: k kick the copy again, t the triangles, r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'k' => {
                if let Some(gpu) = gpu {
                    render(gpu, None);
                }
            }
            b't' => {
                if let Some(gpu) = gpu {
                    triangles(gpu);
                }
            }
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
