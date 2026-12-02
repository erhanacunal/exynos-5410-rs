//! A small API over the SGX544MP3 for an application (`docs/gpu-render.md`, G3): the GPU
//! started, programs, buffers and textures put in GPU memory once, a frame of draws a frame,
//! shown at the vertical sync.
//!
//! - [`Gpu::start`]: the GPU powered and its microkernel running, with a render context and the
//!   program cache, in GPU memory of its own.
//! - [`Gpu::program`]: a vertex program and a pixel program of our own (compiled by
//!   `exynos_5410_usc`, on the host) that go together; [`Gpu::vertices`], [`Gpu::indices`]:
//!   buffers drawn by every frame without being copied; [`Gpu::texture`]: a texture, twiddled,
//!   with its mip levels.
//! - [`Display`]: the window the bootloader left on, triple buffered: a frame is rendered into
//!   a buffer not on screen, flipped to at the vertical sync, with two frames in flight (the
//!   next one built and kicked while the GPU renders the one before).
//! - [`Frame`]: the draws of a frame, each a [`Draw`]: program, layout, buffers, uniforms,
//!   textures and [`State`]; [`Display::present`] renders it.
//!
//! The application initialises the interrupt controller (`irq::init`) before [`Gpu::start`] and
//! enables IRQs: a frame is waited for asleep in `wfi`, woken by the GPU's interrupt. A periodic
//! timer tick bounds a missed wake-up.

use core::sync::atomic::{AtomicU32, Ordering};

use super::fimd::{self, Framebuffer, Window};
use super::mct::Mct;
use super::sgx;
use super::sgx_mem::{self, Arena, Buffer, Memory};
use super::sgx_mmu::{self, GENERAL_HEAP, Mmu, PDS_PIXEL_HEAP, PDS_VERTEX_HEAP};
use super::sgx_render::{
    self, Blend, Buffers, Cull, Depth, Element, Filter, IndexBuffer, Layout, MAX_MESHES, Mesh, Output, OwnPixelProgram,
    OwnVertex, PixelShader, Programs, RenderContext, RenderTarget, Scene, Shading, Status, Surface, TexelFormat,
    TexelLayout, Texture, VertexBuffer, VertexProgram, Viewport, Wrap,
};
use super::sgx_uk::{self, Blobs, Microkernel};
use crate::{irq, soc};

/// What can go wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The blobs are not the documented build's (`tools/sgx_blobs.py`), or there are none.
    Firmware,
    /// The GPU's clock or power domain.
    Power(sgx::Error),
    /// The page table pool is taken: one [`Gpu`] at a time.
    Taken,
    /// GPU memory.
    Memory(sgx_mem::Error),
    /// Loading the microkernel.
    Microkernel(sgx_uk::Error),
    /// The microkernel did not report itself initialised within a second.
    NotStarted,
    /// Building or kicking a render.
    Render(sgx_render::Error),
    /// A texture whose sides are not powers of two (1 to 2048).
    Texture,
    /// A render not done within a second: the GPU hangs.
    Timeout,
}

impl From<sgx::Error> for Error {
    fn from(error: sgx::Error) -> Self {
        Error::Power(error)
    }
}

impl From<sgx_mem::Error> for Error {
    fn from(error: sgx_mem::Error) -> Self {
        Error::Memory(error)
    }
}

impl From<sgx_uk::Error> for Error {
    fn from(error: sgx_uk::Error) -> Self {
        Error::Microkernel(error)
    }
}

impl From<sgx_render::Error> for Error {
    fn from(error: sgx_render::Error) -> Self {
        Error::Render(error)
    }
}

/// GPU interrupts taken.
static GPU_IRQS: AtomicU32 = AtomicU32::new(0);

fn on_gpu(_id: u16) {
    // SAFETY: registered by `Gpu::start` after init script part 1, with the GPU powered.
    match unsafe { sgx::acknowledge_interrupt() } {
        Some(_) => {
            GPU_IRQS.fetch_add(1, Ordering::Relaxed);
        }
        None => irq::unregister(soc::SGX_IRQ),
    }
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

/// The parameter buffer: room for two frames in flight of a few thousand triangles.
const PB_SIZE: u32 = 4 << 20;

/// The GPU, started: its memory, the microkernel, a render context, the program cache.
pub struct Gpu {
    pub(crate) memory: Memory<'static>,
    pub(crate) uk: Microkernel,
    pub(crate) context: RenderContext,
    pub(crate) programs: Programs,
    pub(crate) pixel_event: &'static [u8],
}

impl Gpu {
    /// Powers the GPU up (VPLL, clocks, the G3D domain, init script part 1, reset), puts the
    /// microkernel from `blobs` in GPU memory (`size` bytes of DRAM at `region`, which nothing
    /// else may use) with a render context and the program cache, and starts it. `pixel_event`
    /// is `g_pui32PDSPixelEvent` from `libsrv_um.so`. Registers the GPU's interrupt: `irq::init`
    /// first.
    pub fn start(blobs: &Blobs, pixel_event: &'static [u8], region: u32, size: u32) -> Result<Gpu, Error> {
        let pages = sgx_mmu::take_pages().ok_or(Error::Taken)?;
        Gpu::start_with(blobs, pixel_event, region, size, pages, PB_SIZE)
    }

    /// As [`Gpu::start`], with `pages` for the GPU's page directory (the first) and tables (in
    /// DRAM, one after the other: 4 MiB of mappings each; this crate's pool,
    /// [`sgx_mmu::take_pages`], has 32), and a parameter buffer of `pb_size` bytes (the TA's
    /// output for a frame: some 4 MiB for a few thousand triangles).
    pub fn start_with(
        blobs: &Blobs,
        pixel_event: &'static [u8],
        region: u32,
        size: u32,
        pages: &'static mut [sgx_mmu::Page],
        pb_size: u32,
    ) -> Result<Gpu, Error> {
        if blobs.check().iter().any(|&(_, _, ok)| !ok) || pixel_event.len() != sgx_render::PIXEL_EVENT_SIZE {
            return Err(Error::Firmware);
        }
        sgx::start_vpll()?;
        sgx::clocks_on();
        sgx::power_on()?;
        sgx::init_part1();
        sgx::reset();
        let (directory, tables) = pages.split_first_mut().ok_or(Error::Taken)?;
        let mut memory = Memory::new(Mmu::new(directory, tables), region, size)?;
        let uk = sgx_uk::load(&mut memory, blobs)?;
        let context = sgx_render::create_context(&mut memory, pb_size)?;
        let programs = Programs::new(&mut memory)?;
        memory.mmu().sync();
        sgx::set_directory(memory.mmu().directory_address());
        irq::register(soc::SGX_IRQ, on_gpu);

        let mct = Mct::new();
        let begin = mct.micros();
        sgx_uk::start(&uk);
        while uk.init_status() & sgx_uk::INIT_COMPLETE == 0 {
            if mct.micros() - begin > 1_000_000 {
                return Err(Error::NotStarted);
            }
        }
        Ok(Gpu { memory, uk, context, programs, pixel_event })
    }

    /// Bytes of GPU memory in use.
    pub fn used(&self) -> u32 {
        self.memory.used()
    }

    /// GPU interrupts taken since the start.
    pub fn interrupts(&self) -> u32 {
        GPU_IRQS.load(Ordering::Relaxed)
    }

    /// The GPU's MMU told of pages mapped since it last was: the page tables written out, and
    /// the GPU's cached ones dropped with the next kick.
    pub(crate) fn mapped(&mut self) {
        self.memory.mmu().sync();
        self.uk.owe_cache_control(sgx_uk::CC_INVAL_BIF_PT | sgx_uk::CC_INVAL_BIF_SL);
    }

    /// A program: `vertex`, which reads its vertex in the primary attributes where a draw's
    /// layout puts it and its uniforms in the secondary attributes, and writes the position in
    /// clip space to o0..o3 and the `varyings` (their dimensions, 2 to 4 each) after it; and
    /// `pixel`, which reads the varyings iterated into the primary attributes
    /// ([`PixelShader::input`]), the textures' states and its uniforms in the secondary
    /// attributes, and leaves the colour packed in pa0; blended into the tile by `blend`, if
    /// given.
    pub fn program(
        &mut self,
        vertex: Code,
        pixel: Code,
        varyings: &[u8],
        blend: Option<Blend>,
    ) -> Result<Program, Error> {
        let vertex = VertexProgram::new(&mut self.memory, vertex.words, vertex.temps)?;
        let pixel = PixelShader::blended(&mut self.memory, pixel.words, pixel.temps, varyings, blend)?;
        self.mapped();
        Ok(Program { vertex, pixel })
    }

    /// `words` as vertices in GPU memory, a vertex every `stride` words.
    pub fn vertices(&mut self, words: &[u32], stride: u32) -> Result<VertexBuffer, Error> {
        let buffer = VertexBuffer::new(&mut self.memory, words, stride)?;
        self.mapped();
        Ok(buffer)
    }

    /// `indices` in GPU memory, three a triangle.
    pub fn indices(&mut self, indices: &[u16]) -> Result<IndexBuffer, Error> {
        let buffer = IndexBuffer::new(&mut self.memory, indices)?;
        self.mapped();
        Ok(buffer)
    }

    /// A `width` × `height` texture (powers of two), RGBA8888 and twiddled, sampled as
    /// `sampling` says; `texel` gives level 0's texel (`x`, `y`) (`y` 0 the top line) packed,
    /// red in byte 0. With a mip filter, every level down to 1 × 1, each texel the rounded mean
    /// of the four under it.
    pub fn texture(
        &mut self,
        width: u32,
        height: u32,
        sampling: Sampling,
        texel: impl Fn(u32, u32) -> u32,
    ) -> Result<Texture, Error> {
        if !width.is_power_of_two() || !height.is_power_of_two() || width > 2048 || height > 2048 {
            return Err(Error::Texture);
        }
        let levels = if sampling.mip.is_some() { width.max(height).trailing_zeros() + 1 } else { 1 };
        let texels = sgx_render::level_offset(levels, width, height);
        let buffer = self.memory.alloc(GENERAL_HEAP, 4 * texels, 0x1000, sgx_mem::PLAIN)?;
        for y in 0..height {
            for x in 0..width {
                buffer.write(4 * sgx_render::twiddled(x, y, width, height), texel(x, y));
            }
        }
        let (mut w, mut h) = (width, height);
        for level in 1..levels {
            let above = 4 * sgx_render::level_offset(level - 1, width, height);
            let at = 4 * sgx_render::level_offset(level, width, height);
            let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
            for y in 0..nh {
                for x in 0..nw {
                    // The texels under it: two by two, or two in a line where a side is 1.
                    let mut sum = [0u32; 4];
                    for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let (sx, sy) = ((2 * x + dx).min(w - 1), (2 * y + dy).min(h - 1));
                        let word = buffer.read(above + 4 * sgx_render::twiddled(sx, sy, w, h));
                        for (c, s) in sum.iter_mut().enumerate() {
                            *s += word >> (8 * c) & 0xFF;
                        }
                    }
                    let mean = sum.iter().enumerate().fold(0, |m, (c, s)| m | ((s + 2) / 4) << (8 * c));
                    buffer.write(at + 4 * sgx_render::twiddled(x, y, nw, nh), mean);
                }
            }
            (w, h) = (nw, nh);
        }
        self.mapped();
        Ok(Texture {
            va: buffer.va,
            width,
            height,
            format: TexelFormat::Rgba8888,
            layout: TexelLayout::Twiddled,
            mag: sampling.mag,
            min: sampling.min,
            mip: sampling.mip,
            wrap_s: sampling.wrap_s,
            wrap_t: sampling.wrap_t,
        })
    }
}

/// A program's code: USSE words (a core from `exynos_5410_usc`) and the temporaries it uses.
#[derive(Clone, Copy, Debug)]
pub struct Code<'a> {
    /// The words.
    pub words: &'a [u32],
    /// Its temporaries.
    pub temps: u32,
}

/// A vertex program and the pixel program that takes its varyings ([`Gpu::program`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Program {
    vertex: VertexProgram,
    pixel: PixelShader,
}

/// How a texture is sampled ([`Gpu::texture`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sampling {
    /// When a texel covers more than a pixel.
    pub mag: Filter,
    /// When less, within a level.
    pub min: Filter,
    /// Between mip levels: none (no levels but the first), the nearest, or the two nearest.
    pub mip: Option<Filter>,
    /// Across.
    pub wrap_s: Wrap,
    /// Down.
    pub wrap_t: Wrap,
}

impl Sampling {
    /// Trilinear (bilinear in each level, the two nearest levels blended), repeated.
    pub const TRILINEAR: Sampling = Sampling {
        mag: Filter::Linear,
        min: Filter::Linear,
        mip: Some(Filter::Linear),
        wrap_s: Wrap::Repeat,
        wrap_t: Wrap::Repeat,
    };
    /// Bilinear, one level, clamped to the edges.
    pub const BILINEAR_CLAMPED: Sampling = Sampling {
        mag: Filter::Linear,
        min: Filter::Linear,
        mip: None,
        wrap_s: Wrap::ClampToEdge,
        wrap_t: Wrap::ClampToEdge,
    };
}

/// What a draw does with the pixels: where clip space lands on the target, the depth test, and
/// which triangles are culled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    /// The viewport.
    pub viewport: Viewport,
    /// The depth test (in the tile, on chip: depth does not carry from one frame to the next).
    pub depth: Depth,
    /// The triangles dropped by their winding on screen ([`Cull::Clockwise`]: GL's back
    /// faces, counterclockwise front faces with y up).
    pub cull: Cull,
}

/// One draw: `glDrawElements` of a program with everything it reads.
#[derive(Clone, Copy, Debug)]
pub struct Draw<'a> {
    /// The programs.
    pub program: &'a Program,
    /// Where each vertex's words go in the primary attributes the vertex program reads.
    pub layout: &'a [Element],
    /// The vertices.
    pub vertices: &'a VertexBuffer,
    /// The triangles.
    pub indices: &'a IndexBuffer,
    /// The vertex program's uniforms, sa0 up.
    pub uniforms: &'a [u32],
    /// The textures the pixel program samples (texture *j*'s state at sa4*j*).
    pub textures: &'a [Texture],
    /// The pixel program's uniforms, after the textures' states.
    pub pixel_uniforms: &'a [u32],
    /// The rest.
    pub state: State,
}

impl<'a> Draw<'a> {
    /// The mesh `sgx_render` draws.
    fn mesh(&self) -> Mesh<'a> {
        Mesh {
            vertices: &[],
            indices: &[],
            shading: Shading::Gouraud,
            viewport: Some(self.state.viewport),
            depth: self.state.depth,
            transform: None,
            colour: None,
            texture: None,
            modulate: false,
            own: None,
            vertex: Some(OwnVertex { program: self.program.vertex, uniforms: self.uniforms }),
            cull: self.state.cull,
            layout: Some(Layout { words: &[], stride: self.vertices.stride, elements: self.layout }),
            pixel: Some(OwnPixelProgram {
                shader: self.program.pixel,
                textures: self.textures,
                uniforms: self.pixel_uniforms,
            }),
            buffers: Some(Buffers { vertices: self.vertices, indices: self.indices }),
        }
    }
}

/// The draws of a frame, in order: at most [`MAX_MESHES`].
pub struct Frame<'a> {
    draws: [Option<Draw<'a>>; MAX_MESHES],
    count: usize,
}

impl Default for Frame<'_> {
    fn default() -> Self {
        Frame::new()
    }
}

impl<'a> Frame<'a> {
    /// No draws: the background alone.
    pub fn new() -> Self {
        Frame { draws: [None; MAX_MESHES], count: 0 }
    }

    /// Adds `draw`, drawn after those before it.
    pub fn draw(&mut self, draw: Draw<'a>) -> Result<(), Error> {
        let slot = self.draws.get_mut(self.count).ok_or(Error::Render(sgx_render::Error::TooManyMeshes))?;
        *slot = Some(draw);
        self.count += 1;
        Ok(())
    }

    /// Its scene, from `arena`.
    fn scene(&self, arena: &mut Arena, programs: &Programs, output: &Output) -> Result<Scene, sgx_render::Error> {
        let Some(Some(first)) = self.draws.first() else {
            return Scene::new(arena, programs, output, &[]);
        };
        let first = first.mesh();
        let meshes: [Mesh; MAX_MESHES] = core::array::from_fn(|i| self.draws[i].map_or(first, |d| d.mesh()));
        Scene::new(arena, programs, output, &meshes[..self.count])
    }
}

/// Frames in flight at most: one for each of the render target's RT data.
const IN_FLIGHT: usize = sgx_render::RT_DATA;

/// What a frame owns, in each of two arenas (one a frame in flight): its uniforms, MTE states,
/// the PDS programs that name them, its VDM stream. Enough for [`MAX_MESHES`] draws of 256
/// uniforms each.
const ARENA: [(u32, u32); 3] = [(GENERAL_HEAP, 32 << 10), (PDS_VERTEX_HEAP, 16 << 10), (PDS_PIXEL_HEAP, 16 << 10)];

/// How the frames went since the display was made ([`Display::stats`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Frames shown.
    pub shown: u32,
    /// Vertical syncs from one flip to the next: 1, 2, 3 or more (index 0 unused).
    pub refreshes: [u32; 4],
    /// Flips the next vertical sync did not take.
    pub late: u32,
    /// Vertical syncs waited for in vain (100 ms).
    pub missed: u32,
    /// Frames kicked into the buffer on screen (must stay 0).
    pub on_screen: u32,
    /// Frames kicked while the GPU had one in flight.
    pub overlapped: u32,
    /// Microseconds spent building scenes.
    pub build_us: u64,
}

/// The screen, triple buffered: the bootloader's framebuffer and two back buffers of its
/// layout, each frame rendered into one that is not on screen and flipped to at the vertical
/// sync. A render target of the screen's size, an output for each buffer, a frame's arena for
/// each frame in flight.
pub struct Display {
    window: Window,
    width: u32,
    height: u32,
    target: RenderTarget,
    /// The two back buffers, then the framebuffer.
    buffers: [Buffer; 3],
    outputs: [Output; 3],
    arenas: [Arena; IN_FLIGHT],
    /// A TA and a render status word for each frame in flight.
    status: Buffer,
    kicked: u32,
    shown: u32,
    last_flip: u32,
    stats: Stats,
}

impl Display {
    /// The display of `window`, which scans `fb` out, with `background` under every frame (a
    /// texture stretched over the screen: see [`Output::with_background`]). Takes FIMD1's frame
    /// interrupt.
    pub fn new(gpu: &mut Gpu, window: Window, fb: &Framebuffer, background: &Texture) -> Result<Display, Error> {
        let memory = &mut gpu.memory;
        let target = sgx_render::create_target(memory, &gpu.context, fb.width, fb.height)?;
        // Cache consistent: the GPU's system level cache is bypassed, so what it writes reaches
        // DRAM for the display controller without a flush.
        let size = (fb.stride * fb.height as usize) as u32;
        let front = memory.map_physical(GENERAL_HEAP, fb.base as u32, size, sgx_mem::CONSISTENT)?;
        let back = memory.alloc(GENERAL_HEAP, size, 0x1000, sgx_mem::CONSISTENT)?;
        let other = memory.alloc(GENERAL_HEAP, size, 0x1000, sgx_mem::CONSISTENT)?;
        let buffers = [back, other, front];
        let mut outputs = [None, None, None];
        for (slot, buffer) in outputs.iter_mut().zip(&buffers) {
            let surface = Surface { va: buffer.va, width: fb.width, height: fb.height, stride: fb.stride as u32 };
            *slot =
                Some(Output::with_background(memory, &gpu.programs, &target, background, &surface, gpu.pixel_event)?);
        }
        let outputs = outputs.map(|output| output.expect("made"));
        // Cache consistent: an arena's pages are used again and again, which the system level
        // cache must not keep old lines of.
        let arenas =
            [Arena::new(memory, &ARENA, sgx_mem::CONSISTENT)?, Arena::new(memory, &ARENA, sgx_mem::CONSISTENT)?];
        let status = memory.alloc(GENERAL_HEAP, 8 * IN_FLIGHT as u32, 0x10, sgx_mem::CONSISTENT)?;
        gpu.mapped();
        irq::register(fimd::VSYNC_IRQ, on_vsync);
        fimd::enable_vsync_interrupt();
        let display = Display {
            window,
            width: fb.width,
            height: fb.height,
            target,
            buffers,
            outputs,
            arenas,
            status,
            kicked: 0,
            shown: 0,
            last_flip: VSYNCS.load(Ordering::Relaxed),
            stats: Stats::default(),
        };
        Ok(display)
    }

    /// Pixels across.
    pub fn width(&self) -> u32 {
        self.width
    }

    /// Lines.
    pub fn height(&self) -> u32 {
        self.height
    }

    /// A viewport over the whole screen, depths 0 to 1.
    pub fn viewport(&self) -> Viewport {
        Viewport { x: 0.0, y: 0.0, width: self.width as f32, height: self.height as f32, near: 0.0, far: 1.0 }
    }

    /// How the frames went.
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// The buffer of the last frame shown, if one was: on screen until the next flip, and
    /// written by no render once [`Display::finish`] returned.
    pub fn shown_buffer(&self) -> Option<Buffer> {
        self.shown.checked_sub(1).map(|n| *self.buffer(n))
    }

    /// The buffer frame `n` renders into.
    fn buffer(&self, n: u32) -> &Buffer {
        &self.buffers[n as usize % self.buffers.len()]
    }

    /// The status words of frame `n`: its TA's and its render's addresses.
    fn status_of(&self, n: u32) -> (u32, u32) {
        let at = self.status.va + 8 * (n as usize % IN_FLIGHT) as u32;
        (at, at + 4)
    }

    /// The value frame `n`'s status words get: its number under a tag.
    fn done_value(tag: u32, n: u32) -> u32 {
        tag | n & 0xFF_FFFF
    }

    /// Renders `frame` into the next buffer: first, with two frames in flight, the older is
    /// waited for and flipped to at the next vertical sync (so a frame reaches the screen two
    /// presents after its own; [`Display::finish`] shows the rest). Then the frame's scene is
    /// built in its arena and kicked.
    pub fn present(&mut self, gpu: &Gpu, frame: &Frame) -> Result<(), Error> {
        if self.kicked - self.shown == IN_FLIGHT as u32 {
            self.retire()?;
        }
        let n = self.kicked;
        let mct = Mct::new();
        let begin = mct.micros();
        let slot = n as usize % IN_FLIGHT;
        let output = &self.outputs[n as usize % self.outputs.len()];
        let scene = frame.scene(&mut self.arenas[slot], &gpu.programs, output)?;
        // The arena's words are at the addresses an earlier frame's were: the GPU's data caches
        // must not keep what was there.
        gpu.uk.owe_cache_control(sgx_uk::CC_INVAL_DATA);
        self.stats.build_us += mct.micros() - begin;

        let (ta, render) = self.status_of(n);
        let status =
            Status { ta: (ta, Self::done_value(0x7A00_0000, n)), render: (render, Self::done_value(0x3D00_0000, n)) };
        if self.window.scanning() == self.buffer(n).pa {
            self.stats.on_screen += 1;
        }
        if self.target.in_flight() > 0 {
            self.stats.overlapped += 1;
        }
        sgx_render::kick(&gpu.uk, &gpu.context, &self.target, &scene, status, None)?;
        self.kicked += 1;
        Ok(())
    }

    /// Waits for every frame kicked and shows each in turn.
    pub fn finish(&mut self) -> Result<(), Error> {
        while self.shown < self.kicked {
            self.retire()?;
        }
        Ok(())
    }

    /// The oldest frame in flight: waited for, flipped to at the next vertical sync, its arena
    /// taken back. After the flip the buffer shown before is free.
    fn retire(&mut self) -> Result<(), Error> {
        let n = self.shown;
        let (_, render) = self.status_of(n);
        if sgx_render::wait(&self.status, render - self.status.va, Self::done_value(0x3D00_0000, n), 1_000_000)
            .is_none()
        {
            return Err(Error::Timeout);
        }
        let seen = VSYNCS.load(Ordering::Relaxed);
        let pa = self.buffer(n).pa;
        self.window.set_buffer(pa);
        if !wait_vsync(seen, 100_000) {
            self.stats.missed += 1;
        }
        if self.window.scanning() != pa {
            self.stats.late += 1;
        }
        let count = VSYNCS.load(Ordering::Relaxed);
        if n > 0 {
            self.stats.refreshes[((count - self.last_flip) as usize).min(3)] += 1;
        }
        self.last_flip = count;
        self.arenas[n as usize % IN_FLIGHT].reset();
        self.shown += 1;
        self.stats.shown += 1;
        Ok(())
    }
}

/// A 4 × 4 matrix, column by column (as a vertex program reads it from its uniforms: column
/// *j* in sa4*j*..sa4*j*+3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix(pub [f32; 16]);

impl Matrix {
    /// The identity.
    pub const IDENTITY: Matrix =
        Matrix::columns([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]);

    /// From its columns.
    pub const fn columns(c: [[f32; 4]; 4]) -> Matrix {
        let mut m = [0.0; 16];
        let mut j = 0;
        while j < 4 {
            let mut i = 0;
            while i < 4 {
                m[4 * j + i] = c[j][i];
                i += 1;
            }
            j += 1;
        }
        Matrix(m)
    }

    /// `self` × `other`: `other` applied first.
    pub fn mul(&self, other: &Matrix) -> Matrix {
        let (a, b) = (&self.0, &other.0);
        let mut m = [0.0; 16];
        for j in 0..4 {
            for i in 0..4 {
                m[4 * j + i] = (0..4).map(|k| a[4 * k + i] * b[4 * j + k]).sum();
            }
        }
        Matrix(m)
    }

    /// GL's perspective projection for a vertical field of view whose half angle has
    /// cotangent `f`, `aspect` the width over the height, depths `near` to `far` (to −1 and 1).
    pub fn perspective(f: f32, aspect: f32, near: f32, far: f32) -> Matrix {
        let d = near - far;
        Matrix::columns([
            [f / aspect, 0.0, 0.0, 0.0],
            [0.0, f, 0.0, 0.0],
            [0.0, 0.0, (near + far) / d, -1.0],
            [0.0, 0.0, 2.0 * near * far / d, 0.0],
        ])
    }

    /// A move by (`x`, `y`, `z`).
    pub fn translate(x: f32, y: f32, z: f32) -> Matrix {
        Matrix::columns([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [x, y, z, 1.0]])
    }

    /// A scale by `s` every way.
    pub fn scale(s: f32) -> Matrix {
        Matrix::columns([[s, 0.0, 0.0, 0.0], [0.0, s, 0.0, 0.0], [0.0, 0.0, s, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// A turn by `angle` radians about x (y towards z).
    pub fn rotate_x(angle: f32) -> Matrix {
        let (s, c) = sin_cos(angle);
        Matrix::columns([[1.0, 0.0, 0.0, 0.0], [0.0, c, s, 0.0], [0.0, -s, c, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// A turn by `angle` radians about y (z towards x).
    pub fn rotate_y(angle: f32) -> Matrix {
        let (s, c) = sin_cos(angle);
        Matrix::columns([[c, 0.0, -s, 0.0], [0.0, 1.0, 0.0, 0.0], [s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// A turn by `angle` radians about z (x towards y).
    pub fn rotate_z(angle: f32) -> Matrix {
        let (s, c) = sin_cos(angle);
        Matrix::columns([[c, s, 0.0, 0.0], [-s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// Its words, as uniforms.
    pub fn uniforms(&self) -> [u32; 16] {
        self.0.map(f32::to_bits)
    }
}

/// The sine and cosine of `angle` radians (no `libm`: Taylor series on the nearest quarter
/// turn, good to a few ulp).
pub fn sin_cos(angle: f32) -> (f32, f32) {
    use core::f32::consts::FRAC_PI_2;
    let quarter = angle / FRAC_PI_2;
    let turns = (quarter + if quarter < 0.0 { -0.5 } else { 0.5 }) as i32;
    let x = angle - turns as f32 * FRAC_PI_2;
    let x2 = x * x;
    let s = x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0))));
    let c = 1.0 - x2 / 2.0 * (1.0 - x2 / 12.0 * (1.0 - x2 / 30.0 * (1.0 - x2 / 56.0)));
    match turns.rem_euclid(4) {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}
