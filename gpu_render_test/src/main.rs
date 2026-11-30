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
//! 4. Then the triangle scenes of `scenes` over the copied source, drawn as `libGLESv2` draws:
//!    an MTE state block, the vertex program, a VDM primitive block for each triangle. Flat
//!    with the positions in pixels (the clear's primitive), Gouraud in pixels and through a
//!    viewport, then two triangles without and with the depth test, overlapping and
//!    intersecting. Each pixel is checked against a reference rasteriser.
//!
//! 5. Then depth across renders through a depth buffer: the near triangle with its depth
//!    stored, then the far one in a render of its own that loads it (hidden where the near one
//!    was, though that one is not drawn again), and the far one without the load (whole).
//!
//! 6. Then an animation: a render a frame, each with a scene of its own (the grid textured and
//!    modulated, turned a little further), built in GPU memory handed back once the frame is
//!    rendered (`Memory::mark`, `release`), into a render context and target of its own. Each
//!    frame waits for its own status value asleep in `wfi` (the GPU's interrupt wakes it), a
//!    few frames are checked as the scenes are. Double buffered: each frame is rendered into
//!    the buffer not on screen (the framebuffer and a back buffer in turn), then the window is
//!    flipped to it (`Window::set_buffer`, taken at the next vertical sync) and the CPU sleeps
//!    until that vertical sync (FIMD1's frame interrupt). Then the context and the target are cleaned up
//!    (`SGXMKIF_CMD_CLEANUP`) and their memory handed back, and the copy is rendered again with
//!    the first context.
//!
//! Keys afterwards: `k` kick the copy again, `t` the triangles again (each into a cleared
//! framebuffer), `z` the depth buffer's renders again, `a` the animation again, `r` restart,
//! `d` download mode.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use exynos_5410_rs::drivers::dsim::Dsim;
use exynos_5410_rs::drivers::fimd::{self, Window};
use exynos_5410_rs::drivers::s6e8fa0::{self, Brightness, aid};
use exynos_5410_rs::drivers::mct::{LocalTimer, Mct};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sgx::{self, BifFault};
use exynos_5410_rs::drivers::sgx_mem::{self, Buffer, Memory, Packed};
use exynos_5410_rs::drivers::sgx_mmu::{self, GENERAL_HEAP, Mmu};
use exynos_5410_rs::drivers::sgx_render::{self, DepthBuffer, DepthPass, Output, Programs, RenderContext, RenderTarget, Scene, Status, Surface};
use exynos_5410_rs::drivers::sgx_uk::{self, Blobs, Microkernel};
use exynos_5410_rs::drivers::sgx_render::Mesh;
use exynos_5410_rs::{BootArgs, console, irq, mmu, print, println, soc};

mod scenes;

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

/// DRAM for the GPU: 32 MiB at 0x58000000, clear of this image (0x40008000, 4 MiB), the stock
/// `sec_log` (0x46000000), `uart_boot`'s load address (0x50000000) and the bootloader's
/// framebuffer (0x67000000). The source surface takes 8 MiB, the depth buffer 8.4.
const GPU_MEMORY: u32 = 0x5800_0000;
const GPU_MEMORY_SIZE: u32 = 32 << 20;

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

/// Timer ticks: they wake a `wfi` that the GPU's interrupt should have (a safety net, and the
/// way [`sgx_render::wait`]'s timeout is noticed).
static TICKS: AtomicU32 = AtomicU32::new(0);
const TICK_HZ: u32 = 100;

fn on_tick(_id: u16) {
    LocalTimer::new(0).clear_interrupt();
    TICKS.fetch_add(1, Ordering::Relaxed);
}

/// Vertical syncs: FIMD1's frame interrupt, at the start of each.
static VSYNCS: AtomicU32 = AtomicU32::new(0);

fn on_vsync(_id: u16) {
    if fimd::acknowledge_vsync() {
        VSYNCS.fetch_add(1, Ordering::Relaxed);
    }
}

/// Waits asleep (`wfi`) for a vertical sync after the `after`-th; gives up after `timeout_us`.
fn wait_vsync(after: u32, timeout_us: u64) -> bool {
    let mct = Mct::new();
    let begin = mct.micros();
    loop {
        let came = irq::without(|| {
            if VSYNCS.load(Ordering::Relaxed) != after {
                return true;
            }
            irq::wait();
            false
        });
        if came {
            return true;
        }
        if mct.micros() - begin > timeout_us {
            return false;
        }
    }
}

/// The values the microkernel is asked to write at the end of the TA and of the render.
const TA_DONE: u32 = 0x7A00_0001;
const RENDER_DONE: u32 = 0x3D00_0001;

struct Gpu {
    uk: Microkernel,
    context: RenderContext,
    target: RenderTarget,
    /// The program cache, and where the scenes render to and from.
    programs: Programs,
    output: Output,
    scene: Scene,
    triangles: [Scene; scenes::TESTS.len()],
    /// The depth buffer and the two scenes rendered with it.
    depth: DepthBuffer,
    near: Scene,
    far: Scene,
    status: Buffer,
    source: Buffer,
    destination: Buffer,
    surface: Surface,
    /// The window that scans the framebuffer out.
    window: Window,
}

fn main(_args: BootArgs) -> ! {
    // The MMU and the caches: without them every instruction fetch and stack access goes to
    // DRAM, and the checks of 2 million pixels took minutes. GPU memory stays out of the
    // caches (sgx_mem reaches it through DRAM's uncached view; the page tables, the source and
    // the framebuffer are cleaned out before the GPU reads them).
    mmu::enable();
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
    dim_screen();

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
    let gpu = match build(&mut memory, &fb, window) {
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
        gpu.output.background.va,
        gpu.scene.spec_object[0],
        gpu.scene.spec_object[1],
        gpu.scene.spec_object[2]
    );
    println!("  source {:#010x}, destination {:#010x} (physical {:#010x})", gpu.source.va, gpu.destination.va, gpu.destination.pa);
    sgx::set_directory(memory.mmu().directory_address());

    irq::init();
    irq::register(soc::SGX_IRQ, on_gpu);
    irq::register(soc::MCT_LOCAL0_IRQ, on_tick);
    irq::register(fimd::VSYNC_IRQ, on_vsync);
    LocalTimer::new(0).start_periodic(soc::MCT_CLOCK_HZ / TICK_HZ);
    irq::enable();

    let mct = Mct::new();
    let begin = mct.micros();
    sgx_uk::start(&gpu.uk);
    while gpu.uk.init_status() & sgx_uk::INIT_COMPLETE == 0 {
        if mct.micros() - begin > 1_000_000 {
            println!("the microkernel did not initialise in 1 s");
            report(&gpu);
            done(Some((&gpu, &mut memory)))
        }
    }
    println!("microkernel initialised after {} us", mct.micros() - begin);
    match gpu.uk.misc_info(100_000) {
        Some(f) => println!("  GETMISCINFO: core {:#010x} revision {:#010x}, build options {:#010x}", f.core_id, f.core_rev, f.build_options),
        None => println!("  GETMISCINFO: no answer"),
    }

    render(&gpu, &gpu.scene, None, compare);
    println!("\nagain, into the other RT data:");
    render(&gpu, &gpu.scene, None, compare);
    triangles(&gpu);
    depth_across(&gpu);
    animate(&gpu, &mut memory);
    done(Some((&gpu, &mut memory)))
}

/// The panel's brightness for these tests: 10 % (25 of the backlight's 255, about 25 nit), to
/// spare the battery; what the GPU draws is checked in memory, not by eye.
const BRIGHTNESS: u8 = 25;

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

/// Everything in GPU memory: the microkernel, the context, the target, the scene, the
/// surfaces.
fn build(memory: &mut Memory, fb: &exynos_5410_rs::drivers::fimd::Framebuffer, window: Window) -> Result<Gpu, &'static str> {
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
    let depth = sgx_render::create_depth(memory, &target).map_err(|_| "depth buffer")?;
    let status = memory.alloc(GENERAL_HEAP, 16, 0x10, sgx_mem::CONSISTENT).map_err(|_| "status")?;
    let programs = Programs::new(memory).map_err(|_| "programs")?;
    // Every scene of the tests, packed: they stay for the keys to render again.
    let packed = &mut Packed::new(memory);
    let output = Output::new(packed, &programs, &target, &source_surface, &surface, PIXEL_EVENT).map_err(|_| "output")?;
    let mut scene_of = |test: &scenes::Test| {
        scenes::with_meshes(test, &source_surface, |meshes| Scene::new(packed, &programs, &output, meshes)).map_err(|_| "scene")
    };
    let mut triangles = [const { None }; scenes::TESTS.len()];
    for (slot, test) in triangles.iter_mut().zip(scenes::TESTS.iter()) {
        *slot = Some(scene_of(test)?);
    }
    let triangles = triangles.map(|scene| scene.expect("built"));
    let near = scene_of(&scenes::DEPTH_NEAR)?;
    let far = scene_of(&scenes::DEPTH_FAR)?;
    let scene = Scene::new(packed, &programs, &output, &[]).map_err(|_| "scene")?;
    Ok(Gpu { uk, context, target, programs, output, scene, triangles, depth, near, far, status, source, destination, surface, window })
}

/// What the framebuffer is cleared to before a render: magenta, which the pattern never has.
const CLEAR: u32 = 0x00FF_00FF;

/// Each of the [`scenes::TESTS`] in turn.
fn triangles(gpu: &Gpu) {
    for (i, test) in scenes::TESTS.iter().enumerate() {
        println!("\ntriangles, {}:", test.name);
        render(gpu, &gpu.triangles[i], None, |gpu| compare_scene(gpu, &gpu.destination, test, &[], false));
    }
}

/// Depth across renders: the near triangle with its depth stored, the far one loading it, then
/// the far one storing only. The buffer starts at 1.0 (the depth clear, by the CPU): a render
/// neither loads nor stores the tiles no triangle reaches.
fn depth_across(gpu: &Gpu) {
    let d = &gpu.depth.buffer;
    for offset in (0..d.size).step_by(4) {
        // SAFETY: inside the depth buffer, which no Rust object occupies.
        unsafe { ((d.pa + offset) as *mut u32).write_volatile(1.0f32.to_bits()) };
    }
    mmu::clean_dcache_range(d.pa as usize, d.size as usize);

    println!("\ndepth buffer, {}:", scenes::DEPTH_NEAR.name);
    let store = Some(DepthPass { buffer: &gpu.depth, load: false });
    render(gpu, &gpu.near, store, |gpu| compare_scene(gpu, &gpu.destination, &scenes::DEPTH_NEAR, &[], true));
    depth_values(gpu);

    println!("\ndepth buffer, {} with the near one's depth loaded (hidden behind it):", scenes::DEPTH_FAR.name);
    let (near, n) = scenes::placed(&scenes::DEPTH_NEAR);
    let load = Some(DepthPass { buffer: &gpu.depth, load: true });
    render(gpu, &gpu.far, load, |gpu| compare_scene(gpu, &gpu.destination, &scenes::DEPTH_FAR, &near[..n], true));

    println!("\ndepth buffer, {} without the load (whole):", scenes::DEPTH_FAR.name);
    render(gpu, &gpu.far, store, |gpu| compare_scene(gpu, &gpu.destination, &scenes::DEPTH_FAR, &[], true));
    depth_values(gpu);
}

/// What the depth buffer holds: how many values are 1.0 (the clear or the background's), the
/// near triangle's depth, the far one's, or anything else.
fn depth_values(gpu: &Gpu) {
    let d = &gpu.depth.buffer;
    mmu::invalidate_dcache_range(d.pa as usize, d.size as usize);
    let near = scenes::near_depth();
    let far = 1.0 - near; // z 0.5
    let (mut one, mut at_near, mut at_far, mut other) = (0u32, 0u32, 0u32, 0u32);
    let mut first_other = None;
    for offset in (0..d.size).step_by(4) {
        let bits = cached(d, offset);
        let v = f32::from_bits(bits);
        if v == 1.0 {
            one += 1;
        } else if (v - near).abs() < 1e-4 {
            at_near += 1;
        } else if (v - far).abs() < 1e-4 {
            at_far += 1;
        } else {
            other += 1;
            first_other.get_or_insert((offset, bits));
        }
    }
    print!(
        "  depth buffer: {} at 1.0, {} at the near depth ({}), {} at the far ({}), {} other",
        one, at_near, near, at_far, far, other
    );
    match first_other {
        Some((offset, bits)) => println!(" (first at +{:#x}: {:#010x})", offset, bits),
        None => println!(),
    }
}

/// Draws the pattern into the source: through the cached view, then cleaned out to DRAM (much
/// faster than word by word through the uncached one).
fn draw_source(gpu: &Gpu) {
    let s = &gpu.surface;
    for y in 0..s.height {
        let line = (gpu.source.pa + y * s.stride) as *mut u32;
        for x in 0..s.width {
            // SAFETY: inside the source buffer, which is GPU memory only this code writes.
            unsafe { line.add(x as usize).write_volatile(scenes::pattern(x, y, s.width, s.height)) };
        }
    }
    mmu::clean_dcache_range(gpu.source.pa as usize, gpu.source.size as usize);
}

/// Frames the animation renders: one turn of the grid.
const FRAMES: u32 = 240;
/// The frames of it that are checked against the reference rasteriser (a check takes a
/// second or two, so not every one).
const CHECKED: [u32; 4] = [0, 1, FRAMES / 3, FRAMES - 1];

/// A render a frame, each frame's scene built anew in GPU memory handed back after it, into a
/// context and a target of the animation's own, which are cleaned up and handed back at the
/// end; then the copy rendered with the first context, to show it is untouched.
fn animate(gpu: &Gpu, memory: &mut Memory) {
    println!("\nanimation: {} frames, a scene each, a render each", FRAMES);
    draw_source(gpu);
    let mct = Mct::new();
    let outer = memory.mark();
    let used_before = memory.used();
    let context = match sgx_render::create_context(memory, sgx_render::PB_SIZE) {
        Ok(context) => context,
        Err(error) => {
            println!("  render context: {:?}", error);
            memory.release(outer);
            return;
        }
    };
    let target = match sgx_render::create_target(memory, &context, gpu.surface.width, gpu.surface.height) {
        Ok(target) => target,
        Err(error) => {
            println!("  render target: {:?}", error);
            memory.release(outer);
            return;
        }
    };
    // The back buffer: a second framebuffer of the window's layout, physically contiguous, for
    // the controller to scan out too; cache consistent, as the first, for what the GPU writes.
    // Each frame is rendered into the one not on screen, then the window flipped to it.
    let back = match memory.alloc(GENERAL_HEAP, gpu.destination.size, 0x1000, sgx_mem::CONSISTENT) {
        Ok(back) => back,
        Err(error) => {
            println!("  back buffer: {:?}", error);
            memory.release(outer);
            return;
        }
    };
    let buffers = [back, gpu.destination];
    let source = Surface { va: gpu.source.va, ..gpu.surface };
    let mut made = [None, None];
    for (slot, buffer) in made.iter_mut().zip(&buffers) {
        let surface = Surface { va: buffer.va, ..gpu.surface };
        match Output::new(memory, &gpu.programs, &target, &source, &surface, PIXEL_EVENT) {
            Ok(output) => *slot = Some(output),
            Err(error) => {
                println!("  output: {:?}", error);
                memory.release(outer);
                return;
            }
        }
    }
    let outputs = made.map(|output| output.expect("made"));
    memory.mmu().sync();
    gpu.uk.owe_cache_control(sgx_uk::CC_INVAL_BIF_PT | sgx_uk::CC_INVAL_BIF_SL);
    println!(
        "  context {:#010x}, target's RT data set {:#010x}, back buffer at {:#010x}, outputs: {} KiB",
        context.hw.va,
        target.rt_data_set.va,
        back.pa,
        (memory.used() - used_before) / 1024
    );
    fimd::enable_vsync_interrupt();
    let vsyncs_before = VSYNCS.load(Ordering::Relaxed);
    // What the flips did: frames rendered into the buffer on screen (which would tear),
    // flips not taken by the vertical sync after them, flips waited for in vain; and between
    // two flips (neither after a checked frame) the vertical syncs and the time.
    let (mut on_screen, mut late, mut missed) = (0u32, 0u32, 0u32);
    let mut refreshes = [0u32; 4];
    let (mut shortest, mut longest, mut intervals, mut interval_us) = (u64::MAX, 0u64, 0u32, 0u64);
    let mut last_flip: Option<(u64, u32)> = None;

    let irqs_before = GPU_IRQS.load(Ordering::Relaxed);
    let ticks_before = TICKS.load(Ordering::Relaxed);
    let (mut build_us, mut render_us, mut worst_render, mut frame_pages) = (0u64, 0u64, 0u64, 0u32);
    let mut failed = None;
    let mut checking_us = 0;
    let begin = mct.micros();
    for frame in 0..FRAMES {
        let mark = memory.mark();
        let test = scenes::animated(frame, FRAMES);
        let t0 = mct.micros();
        // Only what is the frame's own, packed; the code is the program cache's.
        let packed = &mut Packed::new(memory);
        let n = (frame % 2) as usize;
        let built = scenes::with_meshes(&test, &source, |meshes: &[Mesh]| Scene::new(packed, &gpu.programs, &outputs[n], meshes));
        let scene = match built {
            Ok(scene) => scene,
            Err(error) => {
                println!("  frame {}: scene: {:?}", frame, error);
                failed = Some(frame);
                memory.release(mark);
                break;
            }
        };
        memory.mmu().sync();
        // The new scene's pages are at the addresses the last one's were: the BIF's page table
        // and system level caches, and the GPU's data caches, must not keep what was there.
        gpu.uk.owe_cache_control(sgx_uk::CC_INVAL_BIF_PT | sgx_uk::CC_INVAL_BIF_SL | sgx_uk::CC_INVAL_DATA);
        build_us += mct.micros() - t0;

        // Each frame its own values, so nothing is reset between them.
        let ta = 0x7A00_0000 | frame;
        let done = 0x3D00_0000 | frame;
        let status = Status { ta: (gpu.status.va, ta), render: (gpu.status.va + 4, done) };
        if gpu.window.scanning() == buffers[n].pa {
            on_screen += 1;
        }
        if let Err(error) = sgx_render::kick(&gpu.uk, &context, &target, &scene, status, None) {
            println!("  frame {}: kick: {:?}", frame, error);
            failed = Some(frame);
            memory.release(mark);
            break;
        }
        match sgx_render::wait(&gpu.status, 4, done, 1_000_000) {
            Some(us) => {
                render_us += us;
                worst_render = worst_render.max(us);
            }
            None => {
                println!("  frame {}: no render status in 1 s (word {:#010x})", frame, gpu.status.read(4));
                // The GPU may still read the scene: it is not handed back.
                failed = Some(frame);
                break;
            }
        }
        if CHECKED.contains(&frame) {
            let c = mct.micros();
            mmu::invalidate_dcache_range(buffers[n].pa as usize, buffers[n].size as usize);
            println!("  frame {} (into {:#010x}):", frame, buffers[n].pa);
            compare_scene(gpu, &buffers[n], &test, &[], false);
            checking_us += mct.micros() - c;
        }

        // The flip: taken at the next vertical sync, after which the other buffer is free.
        let seen = VSYNCS.load(Ordering::Relaxed);
        gpu.window.set_buffer(buffers[n].pa);
        if !wait_vsync(seen, 100_000) {
            missed += 1;
        }
        if gpu.window.scanning() != buffers[n].pa {
            late += 1;
        }
        let (now, count) = (mct.micros(), VSYNCS.load(Ordering::Relaxed));
        if let Some((at, then)) = last_flip
            && !CHECKED.contains(&frame)
            && !CHECKED.contains(&frame.wrapping_sub(1))
        {
            refreshes[((count - then) as usize).min(3)] += 1;
            let us = now - at;
            (shortest, longest, intervals, interval_us) = (shortest.min(us), longest.max(us), intervals + 1, interval_us + us);
        }
        last_flip = Some((now, count));
        frame_pages = memory.release(mark);
    }
    // The window back on the first framebuffer, as the other tests and the keys expect.
    if gpu.window.scanning() != gpu.destination.pa {
        let seen = VSYNCS.load(Ordering::Relaxed);
        gpu.window.set_buffer(gpu.destination.pa);
        wait_vsync(seen, 100_000);
    }
    let vsyncs = VSYNCS.load(Ordering::Relaxed) - vsyncs_before;
    fimd::disable_vsync_interrupt();
    let total = (mct.micros() - begin - checking_us).max(1);
    let rendered = failed.unwrap_or(FRAMES) as u64;
    if rendered > 0 {
        println!(
            "  {} frames in {} ms without the checks: {}.{} frames/s; each built in {} us, rendered in {} us (worst {}), {} pages a frame handed back",
            rendered,
            total / 1000,
            rendered * 1_000_000 / total,
            rendered * 10_000_000 / total % 10,
            build_us / rendered,
            render_us / rendered,
            worst_render,
            frame_pages
        );
    }
    println!(
        "  flips: {} frames rendered into the buffer on screen, {} flips not taken by the next vertical sync, {} vertical syncs waited for in vain; {} vertical syncs in all",
        on_screen, late, missed, vsyncs
    );
    if intervals > 0 {
        println!(
            "  between flips ({} not next to a check): 1 vertical sync {} times, 2 {} times, 3 or more {} times; {} us on average ({} to {}), {}.{} flips/s",
            intervals,
            refreshes[1],
            refreshes[2],
            refreshes[3],
            interval_us / intervals as u64,
            shortest,
            longest,
            1_000_000 * intervals as u64 / interval_us,
            10_000_000 * intervals as u64 / interval_us % 10
        );
    }
    println!("  the window scans {:#010x} again", gpu.window.scanning());
    println!(
        "  GPU interrupts {}, timer ticks {} meanwhile; complete count {}",
        GPU_IRQS.load(Ordering::Relaxed) - irqs_before,
        TICKS.load(Ordering::Relaxed) - ticks_before,
        target.complete_count()
    );
    if failed.is_some() {
        println!("  the animation's context and target are left as they are");
        report(gpu);
        return;
    }

    let begin = mct.micros();
    let target_done = sgx_render::destroy_target(&gpu.uk, target);
    let context_done = sgx_render::destroy_context(&gpu.uk, context);
    println!(
        "  cleanup: target {:?}, context {:?}, in {} us; cleanup status {:#x}",
        target_done,
        context_done,
        mct.micros() - begin,
        gpu.uk.host_ctl.read(0x08)
    );
    if target_done.is_err() || context_done.is_err() {
        report(gpu);
        return;
    }
    let pages = memory.release(outer);
    memory.mmu().sync();
    gpu.uk.owe_cache_control(sgx_uk::CC_INVAL_BIF_PT | sgx_uk::CC_INVAL_BIF_SL);
    println!("  {} pages handed back, {} KiB in use", pages, memory.used() / 1024);

    println!("\nthe copy again, with the first context:");
    render(gpu, &gpu.scene, None, compare);
}

/// Draws the pattern into the source, clears the framebuffer to [`CLEAR`], kicks `scene` with
/// `depth`, waits for the status words, and checks the result with `check`.
fn render(gpu: &Gpu, scene: &Scene, depth: Option<DepthPass>, check: impl FnOnce(&Gpu)) {
    let mct = Mct::new();
    let s = &gpu.surface;
    let begin = mct.micros();
    draw_source(gpu);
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
    let kicked = match sgx_render::kick(&gpu.uk, &gpu.context, &gpu.target, scene, status, depth) {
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
    // The checks read the framebuffer through the cache: drop whatever lines of it the cache
    // took since the clear (speculative fetches), so that the reads come from what the GPU
    // wrote. The source the GPU only read: its lines are still what the CPU drew.
    mmu::invalidate_dcache_range(gpu.destination.pa as usize, gpu.destination.size as usize);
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
    check(gpu);
    report(gpu);
}

/// The word at byte `offset` of `buffer` through the cached view of DRAM (its physical
/// address, identity mapped write-back): many times faster than [`Buffer::read`]'s uncached
/// view for reading whole surfaces. Only for what the cache holds no stale lines of: the
/// source after the CPU drew it, the framebuffer after [`render`] invalidated it.
fn cached(buffer: &Buffer, offset: u32) -> u32 {
    assert!(offset + 4 <= buffer.size, "read past a buffer");
    // SAFETY: inside the buffer, DRAM no Rust object occupies, mapped by `mmu::enable`.
    unsafe { ((buffer.pa + offset) as *const u32).read() }
}

/// The largest difference of one channel between two 0xRRGGBB colours.
fn channel_error(a: u32, b: u32) -> u32 {
    (0..3).map(|i| (((a >> (8 * i)) & 0xFF) as i32 - ((b >> (8 * i)) & 0xFF) as i32).unsigned_abs()).max().unwrap_or(0)
}

/// Tiles across and down a 1080×1920 surface: for [`compare_scene`]'s tally of the tiles a
/// render with a depth buffer leaves alone.
const TILES: (u32, u32) = (1080u32.div_ceil(32), 1920u32.div_ceil(32));

/// The framebuffer after a triangle scene, against [`scenes::expected_over`] with the depth of
/// `carried` loaded first: where a triangle should show, its colour within 2 in each channel;
/// elsewhere, the source's exactly. With `empty_tiles` (a render with a depth buffer, which
/// leaves tiles no triangle reaches alone), a pixel may instead still hold [`CLEAR`] if no
/// triangle colours a pixel of its tile.
fn compare_scene(gpu: &Gpu, destination: &Buffer, test: &scenes::Test, carried: &[scenes::Spec], empty_tiles: bool) {
    let s = &gpu.surface;
    let begin = Mct::new().micros();
    let (specs, count) = scenes::placed(test);
    let specs = &specs[..count];
    let (mut drawn, mut drawn_right, mut source, mut source_right, mut skipped) = (0u32, 0u32, 0u32, 0u32, 0u32);
    let mut worst = 0;
    let mut shown = 0;
    // Per tile: whether it has a pixel a triangle should colour (an edge pixel, unchecked, may
    // be one no sample of the tile's falls in), and how many of its pixels still hold CLEAR.
    let mut reached = [false; (TILES.0 * TILES.1) as usize];
    let mut untouched = [0u16; (TILES.0 * TILES.1) as usize];
    // Each line checked against only the triangles that reach it (a few of a grid's 96), in
    // drawing order: the check of every pixel against every triangle took minutes.
    let mut line = [specs[0]; scenes::MAX_SPECS];
    for y in 0..s.height {
        let n = scenes::reaching(specs, y as f32 + 0.5, &mut line);
        let specs = &line[..n];
        for x in 0..s.width {
            let offset = y * s.stride + 4 * x;
            let got = cached(destination, offset) & 0x00FF_FFFF;
            let want = cached(&gpu.source, offset) & 0x00FF_FFFF;
            let texture = test.texture.then_some((s.width, s.height, test.modulate));
            let tile = ((y / 32) * TILES.0 + x / 32) as usize;
            let wrong = match scenes::expected_over(carried, specs, test.colour.as_ref(), texture, x as f32 + 0.5, y as f32 + 0.5) {
                None => {
                    skipped += 1;
                    None
                }
                Some(Some(colour)) => {
                    drawn += 1;
                    reached[tile] = true;
                    let error = channel_error(got, colour);
                    worst = worst.max(error);
                    if error <= 2 {
                        drawn_right += 1;
                        None
                    } else {
                        Some(colour)
                    }
                }
                Some(None) => {
                    source += 1;
                    if got == want {
                        source_right += 1;
                        None
                    } else if empty_tiles && got == CLEAR & 0x00FF_FFFF {
                        untouched[tile] += 1;
                        None
                    } else {
                        Some(want)
                    }
                }
            };
            if let Some(expected) = wrong
                && shown < 6
            {
                println!("  ({}, {}): {:#08x}, expected {:#08x}", x, y, got, expected);
                shown += 1;
            }
        }
    }
    println!(
        "scene: {} of {} triangle pixels right (worst channel error {}), {} of {} others the source's, {} on edges not checked ({} ms)",
        drawn_right,
        drawn,
        worst,
        source_right,
        source,
        skipped,
        (Mct::new().micros() - begin) / 1000
    );
    if empty_tiles {
        // Tiles left alone must be whole tiles no triangle reaches.
        let (mut tiles, mut pixels, mut wrong) = (0, 0u32, 0u32);
        for (tile, &n) in untouched.iter().enumerate() {
            if n != 0 {
                tiles += 1;
                pixels += n as u32;
                if reached[tile] {
                    wrong += n as u32;
                }
            }
        }
        println!(
            "  of the others, {} in {} tiles still {:#08x} (tiles left alone), {} of them in tiles a triangle colours",
            pixels,
            tiles,
            CLEAR & 0x00FF_FFFF,
            wrong
        );
    }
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
            let got = cached(&gpu.destination, offset) & 0x00FF_FFFF;
            let want = cached(&gpu.source, offset) & 0x00FF_FFFF;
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
        println!(
            "core {}: BIF 3D/ZLS req base {:#010x} {:#010x}, ISP ZLS ctl {:#010x}, Z load/store {:#010x} {:#010x}, stencil {:#010x} {:#010x}",
            core,
            r(0xCAC),
            r(0xCB0),
            r(0x480),
            r(0x484),
            r(0x488),
            r(0x48C),
            r(0x490)
        );
    }
}

fn done(mut gpu: Option<(&Gpu, &mut Memory)>) -> ! {
    println!("gpu_render_test done. Keys: k kick the copy again, t the triangles, z the depth buffer, a the animation, r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'k' => {
                if let Some((gpu, _)) = &gpu {
                    render(gpu, &gpu.scene, None, compare);
                }
            }
            b'z' => {
                if let Some((gpu, _)) = &gpu {
                    depth_across(gpu);
                }
            }
            b't' => {
                if let Some((gpu, _)) = &gpu {
                    triangles(gpu);
                }
            }
            b'a' => {
                if let Some((gpu, memory)) = &mut gpu {
                    animate(gpu, memory);
                }
            }
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
