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
use exynos_5410_rs::drivers::sgx_render::{self, RenderContext, RenderTarget, Scene, Status, Surface};
use exynos_5410_rs::drivers::sgx_uk::{self, Blobs, Microkernel};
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

struct Gpu {
    uk: Microkernel,
    context: RenderContext,
    target: RenderTarget,
    scene: Scene,
    triangles: [Scene; scenes::TESTS.len()],
    status: Buffer,
    source: Buffer,
    destination: Buffer,
    surface: Surface,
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
    let scene = Scene::new(memory, &target, &source_surface, &surface, PIXEL_EVENT, &[]).map_err(|_| "scene")?;
    let mut triangles = [const { None }; scenes::TESTS.len()];
    for (slot, test) in triangles.iter_mut().zip(scenes::TESTS.iter()) {
        let scene = scenes::with_meshes(test, &source_surface, |meshes| Scene::new(memory, &target, &source_surface, &surface, PIXEL_EVENT, meshes));
        *slot = Some(scene.map_err(|_| "triangle scene")?);
    }
    let triangles = triangles.map(|scene| scene.expect("built"));
    let status = memory.alloc(GENERAL_HEAP, 16, 0x10, sgx_mem::CONSISTENT).map_err(|_| "status")?;
    Ok(Gpu { uk, context, target, scene, triangles, status, source, destination, surface })
}

/// What the framebuffer is cleared to before a render: magenta, which the pattern never has.
const CLEAR: u32 = 0x00FF_00FF;

/// Each of the [`scenes::TESTS`] in turn.
fn triangles(gpu: &Gpu) {
    for (i, test) in scenes::TESTS.iter().enumerate() {
        println!("\ntriangles, {}:", test.name);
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
            unsafe { line.add(x as usize).write_volatile(scenes::pattern(x, y, s.width, s.height)) };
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
    match triangle {
        Some(i) => compare_scene(gpu, &scenes::TESTS[i]),
        None => compare(gpu),
    }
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

/// The framebuffer after a triangle scene, against [`scenes::expected`]: where a triangle
/// should show, its colour within 2 in each channel; elsewhere, the source's exactly.
fn compare_scene(gpu: &Gpu, test: &scenes::Test) {
    let s = &gpu.surface;
    let begin = Mct::new().micros();
    let (specs, count) = scenes::placed(test);
    let specs = &specs[..count];
    let (mut drawn, mut drawn_right, mut source, mut source_right, mut skipped) = (0u32, 0u32, 0u32, 0u32, 0u32);
    let mut worst = 0;
    let mut shown = 0;
    // Each line checked against only the triangles that reach it (a few of a grid's 96), in
    // drawing order: the check of every pixel against every triangle took minutes.
    let mut line = [specs[0]; scenes::MAX_SPECS];
    for y in 0..s.height {
        let n = scenes::reaching(specs, y as f32 + 0.5, &mut line);
        let specs = &line[..n];
        for x in 0..s.width {
            let offset = y * s.stride + 4 * x;
            let got = cached(&gpu.destination, offset) & 0x00FF_FFFF;
            let want = cached(&gpu.source, offset) & 0x00FF_FFFF;
            let texture = test.texture.then_some((s.width, s.height));
            let wrong = match scenes::expected(specs, test.colour.as_ref(), texture, x as f32 + 0.5, y as f32 + 0.5) {
                None => {
                    skipped += 1;
                    None
                }
                Some(Some(colour)) => {
                    drawn += 1;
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
