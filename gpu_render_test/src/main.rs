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
//!    Then the probes of `probes`: pixel programs of constants, each one's result read back
//!    at one pixel against the value it should have (what an instruction does on the GPU).
//!
//! 5. Then depth across renders through a depth buffer: the near triangle with its depth
//!    stored, then the far one in a render of its own that loads it (hidden where the near one
//!    was, though that one is not drawn again), and the far one without the load (whole).
//!
//! 6. Then an animation ([`RUNS`]): a render a frame, each with a scene of its own (the grid
//!    textured and modulated, turned a little further), built in an arena of its own (one for
//!    each frame in flight), into a render context and target of the animation's own. A frame
//!    is waited for by its own status value asleep in `wfi` (the GPU's interrupt wakes it); two
//!    frames checked a run. Runs one frame at a time or two in flight (the next built and
//!    kicked while the GPU renders the one before), unshown as fast as the GPU goes, with the
//!    grid once or 16 times a frame, and shown: triple buffered, each finished frame flipped to
//!    (`Window::set_buffer`, taken at the next vertical sync) while the CPU sleeps until that
//!    vertical sync (FIMD1's frame interrupt). Then the context and the target are cleaned up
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
use exynos_5410_rs::drivers::sgx_mem::{self, Arena, Buffer, Memory, Packed};
use exynos_5410_rs::drivers::sgx_mmu::{self, GENERAL_HEAP, Mmu, PDS_PIXEL_HEAP, PDS_VERTEX_HEAP};
use exynos_5410_rs::drivers::sgx_render::{self, Core, DepthBuffer, DepthPass, Output, Programs, RenderContext, RenderTarget, Scene, PixelShader, Status, Surface, VertexProgram};
use exynos_5410_rs::drivers::sgx_uk::{self, Blobs, Microkernel};
use exynos_5410_rs::drivers::sgx_render::Mesh;
use exynos_5410_rs::{BootArgs, console, irq, mmu, print, println, soc};

mod blend;
mod texture;
mod cube;
mod probes;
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

/// DRAM for the GPU: 64 MiB at 0x58000000, clear of this image (0x40008000, 4 MiB), the stock
/// `sec_log` (0x46000000), `uart_boot`'s load address (0x50000000) and the bootloader's
/// framebuffer (0x67000000). The source surface takes 8 MiB, the depth buffer 8.4, the
/// animation's two back buffers 16.6 and its parameter buffer 4.
const GPU_MEMORY: u32 = 0x5800_0000;
const GPU_MEMORY_SIZE: u32 = 64 << 20;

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
    /// The perspective cube's scenes ([`cube::TESTS`]).
    cubes: [Scene; cube::TESTS.len()],
    /// The blended layers over the cube ([`blend::LAYERS`]).
    blend: Scene,
    /// The textures' scenes: formats, layouts, filters and wrap modes ([`texture::TESTS`]);
    /// mipmaps ([`texture::MIP_TESTS`]).
    textures: Scene,
    mips: Scene,
    /// The depth buffer and the two scenes rendered with it.
    depth: DepthBuffer,
    near: Scene,
    far: Scene,
    /// The probes ([`probes::PROBES`]), [`probes::PER_SCENE`] a scene.
    probes: [Scene; PROBE_SCENES],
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
        gpu.target.details[0].va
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
    cubes(&gpu);
    println!("
blending, {} layers over the cube:", blend::LAYERS.len());
    render(&gpu, &gpu.blend, None, compare_blend);
    println!("
textures:");
    render(&gpu, &gpu.textures, None, |gpu| compare_textures(gpu, &texture::TESTS));
    println!("
mipmaps:");
    render(&gpu, &gpu.mips, None, |gpu| compare_textures(gpu, &texture::MIP_TESTS));
    run_probes(&gpu);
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
    let mut programs = Programs::new(memory).map_err(|_| "programs")?;
    // The colour transform's and the modulated texture's pixel programs as compiled
    // (`compiled.rs`), not as written by hand.
    programs.replace_core(memory, Core::Colour, &probes::COLOUR_CORE, probes::COLOUR_TEMPS).map_err(|_| "colour core")?;
    programs.replace_core(memory, Core::Modulate, &probes::MODULATE_CORE, probes::MODULATE_TEMPS).map_err(|_| "modulate core")?;
    let codes = probes::PROBES.map(|p| p.code);
    programs.add_probes(memory, &codes).map_err(|_| "probes")?;
    // The predicate scenes' branch programs as compiled. The animation uses none of them, but
    // its rate moves with where programs sit (as `Programs::new`'s note on the predicate
    // programs): allocated before the probes, 197.9 frames a second; after, 205.9 (and 201.5
    // with one more probe).
    for (cond, (core, temps)) in exynos_5410_rs::drivers::usse::Cond::ALL.into_iter().zip(probes::BRANCH_CORES) {
        programs.replace_core(memory, Core::Branch(cond), core, temps).map_err(|_| "branch core")?;
    }
    // The perspective cube's vertex program, compiled (`compiled.rs`).
    let cube_vertex =
        VertexProgram::new(memory, &probes::CUBE_VERTEX_CORE, probes::CUBE_VERTEX_TEMPS).map_err(|_| "cube vertex")?;
    let lit_vertex =
        VertexProgram::new(memory, &probes::LIT_VERTEX_CORE, probes::LIT_VERTEX_TEMPS).map_err(|_| "lit vertex")?;
    let varying_vertex = VertexProgram::new(memory, &probes::VARYING_VERTEX_CORE, probes::VARYING_VERTEX_TEMPS)
        .map_err(|_| "varying vertex")?;
    let varying_pixel =
        PixelShader::new(memory, &probes::VARYING_PIXEL_CORE, probes::VARYING_PIXEL_TEMPS, &cube::VARYINGS)
            .map_err(|_| "varying pixel")?;
    let cube_programs =
        cube::Programs { plain: cube_vertex, lit: lit_vertex, varying: varying_vertex, pixel: varying_pixel };
    let layers = blend::layer_shaders(memory, &probes::BLEND_PIXEL_CORE, probes::BLEND_PIXEL_TEMPS).map_err(|_| "blend pixel")?;
    let blend_programs = blend::Programs { cube: cube_programs, layers };
    let tex_vertex =
        VertexProgram::new(memory, &probes::TEX_VERTEX_CORE, probes::TEX_VERTEX_TEMPS).map_err(|_| "tex vertex")?;
    let tex_pixel = PixelShader::new(memory, &probes::TEX_PIXEL_CORE, probes::TEX_PIXEL_TEMPS, &texture::VARYINGS)
        .map_err(|_| "tex pixel")?;
    let texture_set = texture::build(memory, tex_vertex, tex_pixel).map_err(|_| "textures")?;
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
    let mut cubes = [const { None }; cube::TESTS.len()];
    for (slot, test) in cubes.iter_mut().zip(cube::TESTS.iter()) {
        *slot = Some(
            cube::with_mesh(test, &cube_programs, &source_surface, |meshes| Scene::new(packed, &programs, &output, meshes))
                .map_err(|_| "cube scene")?,
        );
    }
    let cubes = cubes.map(|scene| scene.expect("built"));
    let blend = blend::with_meshes(&blend_programs, &source_surface, |meshes| Scene::new(packed, &programs, &output, meshes))
        .map_err(|_| "blend scene")?;
    let textures = texture::with_meshes(&texture_set, &texture::TESTS, |meshes| Scene::new(packed, &programs, &output, meshes))
        .map_err(|_| "texture scene")?;
    let mips = texture::with_meshes(&texture_set, &texture::MIP_TESTS, |meshes| Scene::new(packed, &programs, &output, meshes))
        .map_err(|_| "mipmap scene")?;
    let mut probe_scenes = [const { None }; PROBE_SCENES];
    for (k, slot) in probe_scenes.iter_mut().enumerate() {
        let first = k * probes::PER_SCENE;
        let n = (probes::PROBES.len() - first).min(probes::PER_SCENE);
        *slot = Some(probes::with_meshes(first, n, |meshes| Scene::new(packed, &programs, &output, meshes)).map_err(|_| "probe scene")?);
    }
    let probes = probe_scenes.map(|scene| scene.expect("built"));
    let scene = Scene::new(packed, &programs, &output, &[]).map_err(|_| "scene")?;
    Ok(Gpu { uk, context, target, programs, output, scene, triangles, cubes, blend, textures, mips, depth, near, far, probes, status, source, destination, surface, window })
}

/// Scenes for [`probes::PROBES`].
const PROBE_SCENES: usize = probes::PROBES.len().div_ceil(probes::PER_SCENE);

/// What the framebuffer is cleared to before a render: magenta, which the pattern never has.
const CLEAR: u32 = 0x00FF_00FF;

/// Each of the [`scenes::TESTS`] in turn.
fn triangles(gpu: &Gpu) {
    for (i, test) in scenes::TESTS.iter().enumerate() {
        println!("\ntriangles, {}:", test.name);
        render(gpu, &gpu.triangles[i], None, |gpu| compare_scene(gpu, &gpu.destination, test, &[], false));
    }
}

/// Each of the [`cube::TESTS`] in turn, checked against both of its models.
fn cubes(gpu: &Gpu) {
    for (i, test) in cube::TESTS.iter().enumerate() {
        println!("
cube, {}:", test.name);
        render(gpu, &gpu.cubes[i], None, |gpu| compare_cube(gpu, test));
    }
}

/// The framebuffer after a cube scene, against each of [`cube::models`]: where a triangle
/// should show, its colour within 2 in each channel; elsewhere, the source's exactly.
fn compare_cube(gpu: &Gpu, test: &cube::Test) {
    let s = &gpu.surface;
    let begin = Mct::new().micros();
    let models = cube::models(test);
    let placed = models.map(|m| cube::placed(test, &m));
    // Per model: triangle pixels and those right, the worst error, others and those right,
    // not checked.
    let mut tally = [[0u32; 6]; 2];
    let mut shown = 0;
    for y in 0..s.height {
        for x in 0..s.width {
            let offset = y * s.stride + 4 * x;
            let got = cached(&gpu.destination, offset) & 0x00FF_FFFF;
            let want = cached(&gpu.source, offset) & 0x00FF_FFFF;
            for (m, (model, t)) in models.iter().zip(tally.iter_mut()).enumerate() {
                let (placed, n) = &placed[m];
                match cube::expected(&placed[..*n], test, *model, (s.width, s.height), x as f32 + 0.5, y as f32 + 0.5) {
                    None => t[5] += 1,
                    Some(Some(colour)) => {
                        t[0] += 1;
                        let error = channel_error(got, colour);
                        t[2] = t[2].max(error);
                        if error <= 2 {
                            t[1] += 1;
                        } else if m == 0 && shown < 6 {
                            println!("  ({}, {}): {:#08x}, expected {:#08x} ({})", x, y, got, colour, model.name);
                            shown += 1;
                        }
                    }
                    Some(None) => {
                        t[3] += 1;
                        if got == want {
                            t[4] += 1;
                        } else if m == 0 && shown < 6 {
                            println!("  ({}, {}): {:#08x}, expected the source's {:#08x} ({})", x, y, got, want, model.name);
                            shown += 1;
                        }
                    }
                }
            }
        }
    }
    for (model, t) in models.iter().zip(tally) {
        println!(
            "{}: {} of {} cube pixels right (worst channel error {}), {} of {} others the source's, {} on edges not checked",
            model.name, t[1], t[0], t[2], t[4], t[3], t[5]
        );
    }
    println!("checked in {} ms", (Mct::new().micros() - begin) / 1000);
}

/// The framebuffer after the blending scene, against [`blend::expected`] over the cube's
/// model (the source's colour where the cube is not): blended, then with the layers opaque.
/// Per layer on top: its pixels, those exact, those within 2 in each channel, the worst error.
fn compare_blend(gpu: &Gpu) {
    let s = &gpu.surface;
    let begin = Mct::new().micros();
    let test = &cube::TESTS[0];
    let model = cube::models(test)[0];
    let (placed, n) = cube::placed(test, &model);
    let mut tally = [[0u32; 4]; blend::LAYERS.len() + 1];
    let (mut opaque_right, mut opaque_checked, mut unchecked, mut shown) = (0, 0, 0, 0);
    for y in 0..s.height {
        for x in 0..s.width {
            let offset = y * s.stride + 4 * x;
            let got = cached(&gpu.destination, offset) & 0x00FF_FFFF;
            let base = match cube::expected(&placed[..n], test, model, (s.width, s.height), x as f32 + 0.5, y as f32 + 0.5) {
                None => {
                    unchecked += 1;
                    continue;
                }
                Some(Some(colour)) => colour,
                Some(None) => cached(&gpu.source, offset) & 0x00FF_FFFF,
            };
            let Some((want, top)) = blend::expected(base, x, y, false) else {
                unchecked += 1;
                continue;
            };
            let error = channel_error(got, want);
            let t = &mut tally[top];
            t[0] += 1;
            t[1] += (error == 0) as u32;
            t[2] += (error <= 2) as u32;
            t[3] = t[3].max(error);
            if error > 2 && shown < 8 {
                println!("  ({}, {}): {:#08x}, expected {:#08x} over {:#08x}", x, y, got, want, base);
                shown += 1;
            }
            if let Some((opaque, _)) = blend::expected(base, x, y, true) {
                opaque_checked += 1;
                opaque_right += (channel_error(got, opaque) <= 2) as u32;
            }
        }
    }
    let mut all = [0u32; 4];
    for (k, t) in tally.iter().enumerate() {
        let name = blend::LAYERS.get(k).map_or("no layer", |l| l.name);
        println!("  {}: {} of {} right (worst channel error {}), {} exact", name, t[2], t[0], t[3], t[1]);
        for i in 0..3 {
            all[i] += t[i];
        }
        all[3] = all[3].max(t[3]);
    }
    println!(
        "blended: {} of {} pixels right (worst channel error {}), {} exact; layers opaque: {} of {} right; {} on edges not checked",
        all[2], all[0], all[3], all[1], opaque_right, opaque_checked, unchecked
    );
    println!("checked in {} ms", (Mct::new().micros() - begin) / 1000);
}

/// The framebuffer after a texture scene: each test's rectangle against [`texture::expected`],
/// the sampled word (byte 0 red, as the pixel program writes it; the framebuffer's 0xAARRGGBB)
/// in all four channels. Per test: its pixels checked, those as expected, the worst error.
fn compare_textures(gpu: &Gpu, tests: &[texture::Test]) {
    let s = &gpu.surface;
    let begin = Mct::new().micros();
    let (mut worst, mut exact, mut checked) = (0, 0, 0);
    for test in tests {
        let [x0, y0, x1, y1] = test.rect.pixels.map(|v| v as u32);
        let (mut n, mut same, mut max, mut shown) = (0, 0, 0, 0);
        for y in y0..y1.min(s.height) {
            for x in x0..x1.min(s.width) {
                let Some((low, high)) = texture::expected(test, x, y) else { continue };
                let word = cached(&gpu.destination, y * s.stride + 4 * x);
                let got = [word >> 16 & 0xFF, word >> 8 & 0xFF, word & 0xFF, word >> 24];
                let error =
                    (0..4).map(|k| low[k].saturating_sub(got[k]).max(got[k].saturating_sub(high[k]))).max().unwrap_or(0);
                n += 1;
                same += (error == 0) as u32;
                max = max.max(error);
                if error > 0 && shown < 4 {
                    println!("    ({}, {}): {:#010x}, expected {:02x?} to {:02x?} (r g b a)", x, y, word, low, high);
                    shown += 1;
                }
            }
        }
        println!("  {}: {} of {} as expected (worst channel error {})", test.name, same, n, max);
        checked += n;
        exact += same;
        worst = worst.max(max);
    }
    println!("textures: {} of {} pixels as expected (worst channel error {})", exact, checked, worst);
    println!("checked in {} ms", (Mct::new().micros() - begin) / 1000);
}

/// The probes, a scene at a time: each one's pa0, read back at its pixel, against what it
/// should be.
fn run_probes(gpu: &Gpu) {
    let mut right = 0;
    for (k, scene) in gpu.probes.iter().enumerate() {
        println!("
probes, scene {}:", k);
        render(gpu, scene, None, |gpu| {
            let first = k * probes::PER_SCENE;
            let n = (probes::PROBES.len() - first).min(probes::PER_SCENE);
            for j in 0..n {
                let p = &probes::PROBES[first + j];
                let (x, y) = probes::pixel(j);
                let got = probes::pa0(cached(&gpu.destination, y * gpu.surface.stride + 4 * x));
                let verdict = if got == p.expected {
                    right += 1;
                    "right"
                } else {
                    "DIFFERS"
                };
                println!("probe {:2}: {:#010x} {} (expected {:#010x}): {}", first + j, got, verdict, p.expected, p.name);
            }
        });
    }
    println!("probes: {} of {} as expected", right, probes::PROBES.len());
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

/// Frames each animation run renders: one turn of the grid.
const FRAMES: u32 = 240;
/// The frames of a run that are checked against the reference rasteriser (a check takes a
/// second or so, so not every one).
const CHECKED: [u32; 2] = [1, FRAMES - 1];
/// The most frames in flight: one for each of the target's RT data.
const MAX_IN_FLIGHT: usize = sgx_render::RT_DATA;

/// One run of the animation.
#[derive(Clone, Copy)]
struct Run {
    name: &'static str,
    /// Frames kicked and not yet finished at most: 1, each waited for before the next is
    /// built; 2, the next built and kicked while the GPU renders the one before.
    in_flight: usize,
    /// Shown: each finished frame flipped to at the vertical sync (the framebuffer and the two
    /// back buffers in turn). Otherwise rendered into the back buffers as fast as the GPU goes,
    /// never shown.
    shown: bool,
    /// How many times each frame draws the grid (one mesh each, all the same): more work for
    /// the TA, each triangle binned again; the ISP's hidden surface removal leaves the pixel
    /// work the same.
    layers: usize,
}

const RUNS: [Run; 5] = [
    Run { name: "one frame at a time, as fast as the GPU goes", in_flight: 1, shown: false, layers: 1 },
    Run { name: "two frames in flight, as fast as the GPU goes", in_flight: 2, shown: false, layers: 1 },
    Run { name: "the grid 16 times a frame, one frame at a time", in_flight: 1, shown: false, layers: 16 },
    Run { name: "the grid 16 times a frame, two frames in flight", in_flight: 2, shown: false, layers: 16 },
    Run { name: "shown, triple buffered, two frames in flight", in_flight: 2, shown: true, layers: 1 },
];

/// The animation's parameter buffer: room for two frames of 16 grids in flight at once.
const ANIMATION_PB: u32 = 4 << 20;

/// What a frame owns, in each of two arenas (one a frame in flight): its vertices, indices,
/// uniforms and VDM stream; its MTE states and the PDS programs that name them; a texture's
/// secondary program. Enough for [`sgx_render::MAX_MESHES`] grids.
const ARENA: [(u32, u32); 3] = [(GENERAL_HEAP, 64 << 10), (PDS_VERTEX_HEAP, 16 << 10), (PDS_PIXEL_HEAP, 8 << 10)];

/// What every run shares: the animation's own context and target, two back buffers, an output
/// for each buffer, an arena for each frame in flight.
struct Animation {
    context: RenderContext,
    target: RenderTarget,
    /// The two back buffers, then the framebuffer.
    buffers: [Buffer; 3],
    outputs: [Output; 3],
    arenas: [Arena; MAX_IN_FLIGHT],
    source: Surface,
}

/// The animation's runs ([`RUNS`]), in a context and a target of its own, which are cleaned up
/// and handed back at the end; then the copy rendered with the first context, to show it is
/// untouched.
fn animate(gpu: &Gpu, memory: &mut Memory) {
    println!("\nanimation: {} runs of {} frames, a scene each", RUNS.len(), FRAMES);
    draw_source(gpu);
    let mct = Mct::new();
    let outer = memory.mark();
    let used_before = memory.used();
    let animation = match prepare(gpu, memory) {
        Ok(animation) => animation,
        Err(what) => {
            println!("  {}", what);
            memory.release(outer);
            return;
        }
    };
    memory.mmu().sync();
    gpu.uk.owe_cache_control(sgx_uk::CC_INVAL_BIF_PT | sgx_uk::CC_INVAL_BIF_SL);
    println!(
        "  context {:#010x} (PB {} pages), target's RT data set {:#010x}, back buffers at {:#010x} and {:#010x}: {} KiB",
        animation.context.hw.va,
        animation.context.pb_pages,
        animation.target.rt_data_set.va,
        animation.buffers[0].pa,
        animation.buffers[1].pa,
        (memory.used() - used_before) / 1024
    );
    let Animation { context, target, buffers, outputs, mut arenas, source } = animation;

    let irqs_before = GPU_IRQS.load(Ordering::Relaxed);
    let mut ok = true;
    for run in RUNS {
        if !run_frames(gpu, &context, &target, &buffers, &outputs, &mut arenas, &source, run) {
            ok = false;
            break;
        }
    }
    println!(
        "\n  GPU interrupts {} in all the runs; complete count {}",
        GPU_IRQS.load(Ordering::Relaxed) - irqs_before,
        target.complete_count()
    );
    if !ok {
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

/// The animation's context, target, buffers, outputs and arenas.
fn prepare(gpu: &Gpu, memory: &mut Memory) -> Result<Animation, &'static str> {
    let context = sgx_render::create_context(memory, ANIMATION_PB).map_err(|_| "render context")?;
    let target = sgx_render::create_target(memory, &context, gpu.surface.width, gpu.surface.height).map_err(|_| "render target")?;
    // The back buffers: framebuffers of the window's layout, physically contiguous, for the
    // controller to scan out too; cache consistent, as the first, for what the GPU writes.
    let size = gpu.destination.size;
    let back = memory.alloc(GENERAL_HEAP, size, 0x1000, sgx_mem::CONSISTENT).map_err(|_| "back buffer")?;
    let other = memory.alloc(GENERAL_HEAP, size, 0x1000, sgx_mem::CONSISTENT).map_err(|_| "back buffer")?;
    let buffers = [back, other, gpu.destination];
    let source = Surface { va: gpu.source.va, ..gpu.surface };
    let mut outputs = [None, None, None];
    for (slot, buffer) in outputs.iter_mut().zip(&buffers) {
        let surface = Surface { va: buffer.va, ..gpu.surface };
        *slot = Some(Output::new(memory, &gpu.programs, &target, &source, &surface, PIXEL_EVENT).map_err(|_| "output")?);
    }
    let outputs = outputs.map(|output| output.expect("made"));
    // Cache consistent: an arena's pages are used again and again, which the GPU's system level
    // cache must not keep old lines of.
    let first = Arena::new(memory, &ARENA, sgx_mem::CONSISTENT).map_err(|_| "arena")?;
    let second = Arena::new(memory, &ARENA, sgx_mem::CONSISTENT).map_err(|_| "arena")?;
    Ok(Animation { context, target, buffers, outputs, arenas: [first, second], source })
}

/// The status words of frame slot `slot`: the TA's and the render's (the status buffer has a
/// pair for each frame in flight).
fn status_of(gpu: &Gpu, slot: usize) -> (u32, u32) {
    let at = gpu.status.va + 8 * slot as u32;
    (at, at + 4)
}

/// One run: [`FRAMES`] frames, each built into an arena of its own and kicked; with
/// `in_flight` 2 the next is built and kicked before the one before is waited for. A frame is
/// retired (waited for, checked if it is one of [`CHECKED`], shown if the run shows, its arena
/// reset) before the frame that takes its arena is built. Returns whether it went through.
#[allow(clippy::too_many_arguments)]
fn run_frames(
    gpu: &Gpu,
    context: &RenderContext,
    target: &RenderTarget,
    buffers: &[Buffer; 3],
    outputs: &[Output; 3],
    arenas: &mut [Arena; MAX_IN_FLIGHT],
    source: &Surface,
    run: Run,
) -> bool {
    println!("\n{}:", run.name);
    let mct = Mct::new();
    // Shown: the back buffers and the framebuffer in turn, frame 0 into a back buffer (the
    // framebuffer is on screen). Not shown: the back buffers only.
    let buffer_count = if run.shown { 3 } else { 2 };
    if run.shown {
        fimd::enable_vsync_interrupt();
    }
    let vsyncs_before = VSYNCS.load(Ordering::Relaxed);
    let (mut on_screen, mut late, mut missed) = (0u32, 0u32, 0u32);
    let mut refreshes = [0u32; 4];
    let mut flip_interval = Interval::new();
    let mut done_interval = Interval::new();
    let (mut build_us, mut most_in_flight, mut busy, mut checking_us, mut most_used) = (0u64, 0u32, 0u32, 0u64, 0u32);
    let mut failed = None;
    let begin = mct.micros();

    'frames: for frame in 0..FRAMES + run.in_flight as u32 {
        // Retire the frame whose arena and status words this one takes.
        if let Some(old) = frame.checked_sub(run.in_flight as u32) {
            let slot = old as usize % run.in_flight;
            let buffer = &buffers[old as usize % buffer_count];
            let (_, render_word) = status_of(gpu, slot);
            let done = 0x3D00_0000 | old;
            if sgx_render::wait(&gpu.status, render_word - gpu.status.va, done, 1_000_000).is_none() {
                println!("  frame {}: no render status in 1 s (word {:#010x})", old, gpu.status.read(render_word - gpu.status.va));
                failed = Some(old);
                break 'frames;
            }
            let checked = CHECKED.contains(&old);
            if !CHECKED.contains(&old.wrapping_sub(1)) && !checked {
                done_interval.mark(mct.micros(), old > 0);
            } else {
                done_interval.restart(mct.micros());
            }
            if checked {
                let c = mct.micros();
                mmu::invalidate_dcache_range(buffer.pa as usize, buffer.size as usize);
                println!("  frame {} (into {:#010x}):", old, buffer.pa);
                compare_scene(gpu, buffer, &scenes::animated(old, FRAMES), &[], false);
                checking_us += mct.micros() - c;
            }
            if run.shown {
                // The flip, taken at the next vertical sync; after it the buffer three frames
                // back is off screen and free.
                let seen = VSYNCS.load(Ordering::Relaxed);
                gpu.window.set_buffer(buffer.pa);
                if !wait_vsync(seen, 100_000) {
                    missed += 1;
                }
                if gpu.window.scanning() != buffer.pa {
                    late += 1;
                }
                let (now, count) = (mct.micros(), VSYNCS.load(Ordering::Relaxed));
                if flip_interval.mark(now, old > 0 && !checked && !CHECKED.contains(&old.wrapping_sub(1))) {
                    refreshes[((count - flip_interval.last_count) as usize).min(3)] += 1;
                }
                flip_interval.last_count = count;
            }
            most_used = most_used.max(arenas[slot].used());
            arenas[slot].reset();
        }
        if frame >= FRAMES {
            continue;
        }

        // Build and kick this one.
        let slot = frame as usize % run.in_flight;
        let b = frame as usize % buffer_count;
        let t0 = mct.micros();
        let test = scenes::animated(frame, FRAMES);
        let arena = &mut arenas[slot];
        let built = scenes::with_meshes(&test, source, |meshes: &[Mesh]| {
            let layered = [meshes[0]; sgx_render::MAX_MESHES];
            Scene::new(arena, &gpu.programs, &outputs[b], &layered[..run.layers.min(layered.len())])
        });
        let scene = match built {
            Ok(scene) => scene,
            Err(error) => {
                println!("  frame {}: scene: {:?}", frame, error);
                failed = Some(frame);
                break;
            }
        };
        // The arena's words are at the addresses an earlier frame's were: the GPU's data caches
        // must not keep what was there (its pages are cache consistent: not in the SLC).
        gpu.uk.owe_cache_control(sgx_uk::CC_INVAL_DATA);
        build_us += mct.micros() - t0;

        let (ta_word, render_word) = status_of(gpu, slot);
        let status = Status { ta: (ta_word, 0x7A00_0000 | frame), render: (render_word, 0x3D00_0000 | frame) };
        if run.shown && gpu.window.scanning() == buffers[b].pa {
            on_screen += 1;
        }
        let in_flight = target.in_flight();
        if in_flight > 0 {
            busy += 1;
        }
        most_in_flight = most_in_flight.max(in_flight + 1);
        if let Err(error) = sgx_render::kick(&gpu.uk, context, target, &scene, status, None) {
            println!("  frame {}: kick: {:?}", frame, error);
            failed = Some(frame);
            break;
        }
    }
    let total = (mct.micros() - begin - checking_us).max(1);

    // The window back on the framebuffer, as the other tests and the keys expect.
    if run.shown {
        if gpu.window.scanning() != gpu.destination.pa {
            let seen = VSYNCS.load(Ordering::Relaxed);
            gpu.window.set_buffer(gpu.destination.pa);
            wait_vsync(seen, 100_000);
        }
        fimd::disable_vsync_interrupt();
    }
    if failed.is_some() {
        return false;
    }
    let frames = FRAMES as u64;
    println!(
        "  {} frames in {} ms without the checks: {}.{} frames/s; built in {} us each (arena: {} bytes at most); {} kicked while the GPU had one in flight, at most {} in flight",
        frames,
        total / 1000,
        frames * 1_000_000 / total,
        frames * 10_000_000 / total % 10,
        build_us / frames,
        most_used,
        busy,
        most_in_flight
    );
    done_interval.print("between two renders' ends");
    if run.shown {
        println!(
            "  flips: {} frames rendered into the buffer on screen, {} flips not taken by the next vertical sync, {} waited for in vain; {} vertical syncs",
            on_screen,
            late,
            missed,
            VSYNCS.load(Ordering::Relaxed) - vsyncs_before
        );
        println!("    vertical syncs between flips: 1 {} times, 2 {} times, 3 or more {} times", refreshes[1], refreshes[2], refreshes[3]);
        flip_interval.print("between two flips");
        println!("  the window scans {:#010x} again", gpu.window.scanning());
    }
    true
}

/// Times between events, those next to a check left out.
struct Interval {
    last: Option<u64>,
    last_count: u32,
    count: u32,
    sum: u64,
    shortest: u64,
    longest: u64,
}

impl Interval {
    fn new() -> Self {
        Interval { last: None, last_count: 0, count: 0, sum: 0, shortest: u64::MAX, longest: 0 }
    }

    /// An event at `now`; the time since the last counts if `counts`. Returns whether it
    /// counted.
    fn mark(&mut self, now: u64, counts: bool) -> bool {
        let counted = match self.last {
            Some(at) if counts => {
                let us = now - at;
                (self.count, self.sum, self.shortest, self.longest) = (self.count + 1, self.sum + us, self.shortest.min(us), self.longest.max(us));
                true
            }
            _ => false,
        };
        self.last = Some(now);
        counted
    }

    /// An event at `now` that starts the next interval only.
    fn restart(&mut self, now: u64) {
        self.last = Some(now);
    }

    fn print(&self, what: &str) {
        if self.count > 0 {
            println!(
                "  {} ({} measured): {} us on average ({} to {}), {}.{} a second",
                what,
                self.count,
                self.sum / self.count as u64,
                self.shortest,
                self.longest,
                1_000_000 * self.count as u64 / self.sum,
                10_000_000 * self.count as u64 / self.sum % 10
            );
        }
    }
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
            let wrong = match scenes::expected_over(carried, specs, test.colour.as_ref(), texture, test.own, x as f32 + 0.5, y as f32 + 0.5) {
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
        gpu.target.last_details().read(0x108),
        gpu.target.last_details().read(0x14C),
        gpu.target.last_details().read(0x150),
        gpu.target.last_details().read(0x154)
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
    println!("gpu_render_test done. Keys: k kick the copy again, t the triangles, c the cubes, z the depth buffer, a the animation, r restart, d download mode.");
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
            b'c' => {
                if let Some((gpu, _)) = &gpu {
                    cubes(gpu);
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
