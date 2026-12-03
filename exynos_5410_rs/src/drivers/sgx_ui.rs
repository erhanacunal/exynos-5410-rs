//! A runtime for a display list player on the SGX544MP3, in the shape of the Exynos 4412
//! crate's `gpu` (the Mali-400's, which ferrite-ui-xxl's player was written for): frames of
//! draws rendered into any buffer in DRAM, meshes whose attributes and uniforms go by name,
//! textures sampled where their texels are.
//!
//! - [`Gpu::start`]: the GPU as [`gpu::Gpu::start_with`] brings it up, and all of DRAM mapped
//!   into the GPU's address space at one place, so that a texture or a target is wherever the
//!   caller's memory is (the CPU writes its textures out of its caches; the GPU's pages are
//!   cache consistent: its system level cache does not keep them).
//! - [`Gpu::shaders`]: a [`Program`] (a vertex and a pixel core from `exynos_5410_usc`, and
//!   the names of what they read) in GPU memory, its pixel program once for each [`Blend`].
//! - [`Gpu::set_target`], [`Gpu::frame`]: a [`Frame`] of an [`Area`] of the target (a render
//!   target of the area's size, kept for the next frames of that size; the area's pixels
//!   written by the end-of-tile program, cleared first by the background object). Its meshes
//!   ([`Frame::mesh`]) are written into the frame's memory, interleaved as the program's
//!   attributes are, and drawn with sequential indices (a mesh of more than 65535 vertices in
//!   several pieces). [`Frame::start`] renders it and waits for the render: a frame of more
//!   draws than one scene takes ([`MAX_MESHES`]) is several renders, the later ones loading
//!   what the one before left (the background object samples the target).
//!
//! [`Frame::only`]: only the blocks of [`BLOCK`] pixels the frame's primitives reach are
//! rendered, the rest left as the target has it (the ISP skips the tiles nothing was binned
//! to; the same render target and output: an [`Output`]'s destination is in its USSE code,
//! which can't be rewritten, so a smaller target a frame is no way). The TA's region clip
//! (the MTE state's header bit 7, two words after the PDS words) drew nothing with any words
//! tried: the caller keeps its primitives inside the blocks itself. The PBE writes all four
//! bytes: the targets keep alpha.
//!
//! The render targets (one for each size of area) and outputs (one for each destination and
//! background) are kept, made on top of the GPU's memory after the start; when one more is
//! needed than are kept ([`TARGETS`], [`OUTPUTS`]: windows and pictures come and go at other
//! addresses), all of them go at once (the targets cleaned up by the microkernel, their memory
//! handed back: [`sgx_mem::Memory::release`]) and the frame makes what it needs again.
//!
//! [`Gpu::power_down`] / [`Gpu::power_up`]: its clocks stopped and started (standby).

use alloc::vec::Vec;

use super::gpu::{self, Code};
use super::mct::Mct;
use super::sgx;
use super::sgx_mem::{self, Arena, Buffer, Packed};
use super::sgx_mmu::{GENERAL_HEAP, PDS_PIXEL_HEAP, PDS_VERTEX_HEAP, Page};
use super::sgx_render::{
    self, Blend as SgxBlend, Buffers, Cull, Element, Factor, IndexBuffer, Layout, Mesh as SgxMesh, Output,
    OwnPixelProgram, OwnVertex, PixelShader, RenderTarget, Scene, Shading, Status, Surface, TexelLayout,
    Texture as SgxTexture, VertexBuffer, VertexProgram, Viewport, Wrap,
};
pub use super::sgx_render::{Compare, Depth, MAX_MESHES, TexelFormat};
use super::sgx_uk::{self, Blobs};
use crate::{cpu, soc};

/// A tile's side, in pixels.
pub const TILE: usize = 16;
/// The cores (USSE pipes and ISPs) that render tiles side by side.
pub const PP_COUNT: usize = 3;
/// Whether a frame may render only some of its tiles ([`Frame::only`]: whole blocks).
pub const PARTIAL: bool = true;

/// The parameter buffer: the TA's output for a frame (some 4 MiB for a few thousand
/// triangles; a screen of text is some ten thousand).
const PB_SIZE: u32 = 16 << 20;
/// A frame's memory: its vertices and VDM streams, its PDS programs and uniforms.
const ARENA: [(u32, u32); 3] = [(GENERAL_HEAP, 16 << 20), (PDS_VERTEX_HEAP, 1 << 20), (PDS_PIXEL_HEAP, 1 << 20)];
/// The most vertices one piece of a mesh has (16-bit indices; whole triangles).
const PIECE: u32 = 65535;
/// What a render with [`Frame::only`] keeps to: blocks of 2 x 2 tiles (32 pixels), as the
/// tiling engine bins primitives (measured).
pub const BLOCK: usize = 32;

/// (measuring) frames started, renders kicked, meshes drawn, pixels of the frames' areas
pub static STATS: [core::sync::atomic::AtomicU32; 4] = [const { core::sync::atomic::AtomicU32::new(0) }; 4];

/// Render targets kept (one for each size of area).
const TARGETS: usize = 8;
/// Outputs kept (one for each destination and background).
const OUTPUTS: usize = 64;
/// How long a render may take.
const RENDER_TIMEOUT_US: u64 = 1_000_000;
/// The most uniform words of a draw's vertex program.
const MAX_UNIFORM_WORDS: usize = 16;
/// The most textures a draw samples.
const MAX_SAMPLERS: usize = 2;
/// The most attributes of a program.
const MAX_ATTRIBUTES: usize = 4;

/// A buffer frames are drawn into, 32 bits a pixel (0xAARRGGBB as the screen shows them), line
/// after line `stride` bytes apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    /// The first pixel's address: in DRAM, a multiple of 4.
    pub address: usize,
    /// Bytes from a line to the next: a multiple of 8.
    pub stride: usize,
    /// Pixels in a line.
    pub width: usize,
    /// Lines.
    pub height: usize,
}

/// How a draw's colours meet what the frame holds there: see [`Draw::blend`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blend {
    /// They replace it.
    Off,
    /// Premultiplied "over": colour + (1 - alpha) x what is there.
    Premultiplied,
    /// "Destination in": what is there times the source's alpha; the source's colour isn't
    /// drawn.
    DestinationIn,
}

impl Blend {
    const ALL: [Blend; 3] = [Blend::Off, Blend::Premultiplied, Blend::DestinationIn];

    fn sgx(self) -> Option<SgxBlend> {
        match self {
            Blend::Off => None,
            Blend::Premultiplied => Some(SgxBlend::func(Factor::One, Factor::OneMinusSrcAlpha)),
            Blend::DestinationIn => Some(SgxBlend::func(Factor::Zero, Factor::SrcAlpha)),
        }
    }
}

/// A texture filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Filter {
    /// The nearest texel.
    Nearest,
    /// The four nearest, weighted (magnified; minified, strided texels are sampled nearest).
    Bilinear,
}

/// What went wrong. The `&'static str`s are the names asked for.
#[derive(Clone, Copy, Debug)]
pub enum Error {
    /// Starting the GPU.
    Gpu(gpu::Error),
    /// GPU memory.
    Memory(sgx_mem::Error),
    /// Building or kicking a render.
    Render(sgx_render::Error),
    /// The frame's memory is used up: fewer draws (a smaller area) a frame.
    OutOfMemory,
    /// The target: outside DRAM, misaligned, or empty.
    BadTarget,
    /// The frame's area: beyond the target, or empty.
    BadArea,
    /// A texture's texels: outside DRAM, misaligned, a side of 0 or past 4096, a stride not a
    /// multiple of 4.
    BadTexels,
    /// The program has no attribute of this name.
    UnknownAttribute(&'static str),
    /// The mesh lacks this attribute of the program.
    MissingAttribute(&'static str),
    /// The attributes do not all have as many vertices.
    VertexCounts,
    /// The mesh has no vertices, or not a multiple of three: triangles.
    NotTriangles,
    /// The program has no uniform of this name.
    UnknownUniform(&'static str),
    /// The uniform takes `want` floats, not `got`.
    UniformSize {
        /// Its name.
        name: &'static str,
        /// Floats it takes.
        want: usize,
        /// Floats given.
        got: usize,
    },
    /// The program has no sampler of this name.
    UnknownSampler(&'static str),
    /// A draw left this sampler without a texture.
    MissingTexture(&'static str),
    /// A program with more attributes, uniforms or samplers than this runtime takes.
    Program,
    /// More render targets or outputs than are kept.
    TooMany,
    /// The microkernel did not clean up a render target ([`TARGETS`] or [`OUTPUTS`] reached):
    /// its memory stays the GPU's.
    Cleanup(sgx_uk::CleanupError),
    /// A render not done within a second: the GPU hangs.
    Timeout,
}

impl From<gpu::Error> for Error {
    fn from(error: gpu::Error) -> Self {
        Error::Gpu(error)
    }
}

impl From<sgx_mem::Error> for Error {
    fn from(error: sgx_mem::Error) -> Self {
        match error {
            sgx_mem::Error::HeapFull | sgx_mem::Error::OutOfMemory => Error::OutOfMemory,
            e => Error::Memory(e),
        }
    }
}

impl From<sgx_render::Error> for Error {
    fn from(error: sgx_render::Error) -> Self {
        match error {
            sgx_render::Error::Memory(sgx_mem::Error::HeapFull | sgx_mem::Error::OutOfMemory) => Error::OutOfMemory,
            e => Error::Render(e),
        }
    }
}

/// Where in the target a frame goes, in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Area {
    /// The left column.
    pub x: usize,
    /// The top line.
    pub y: usize,
    /// Pixels across.
    pub width: usize,
    /// Lines.
    pub height: usize,
}

impl Area {
    /// The area `width` x `height` at column `x`, line `y`.
    pub const fn new(x: usize, y: usize, width: usize, height: usize) -> Self {
        Self { x, y, width, height }
    }
}

/// How long a frame took, in microseconds.
#[derive(Clone, Copy, Debug, Default)]
pub struct Times {
    /// Building its scenes.
    pub gp_us: u64,
    /// Its renders, kick to done.
    pub pps_us: u64,
    /// The whole of [`Frame::start`].
    pub total_us: u64,
    /// Nothing is cleaned here (the frame's memory is uncached): 0.
    pub clean_us: u64,
    /// 0.
    pub clean_bytes: u64,
}

/// Values for a uniform: an `f32` or an array of them.
pub trait Floats {
    /// The values.
    fn floats(&self) -> &[f32];
}

impl Floats for f32 {
    fn floats(&self) -> &[f32] {
        core::slice::from_ref(self)
    }
}

impl<const N: usize> Floats for [f32; N] {
    fn floats(&self) -> &[f32] {
        self
    }
}

impl Floats for [f32] {
    fn floats(&self) -> &[f32] {
        self
    }
}

/// A vertex attribute of a [`Program`]: `size` floats, DMAed to pa`register` up (a vector's
/// first register a multiple of 4 is safest). A vertex has the program's attributes one after
/// the other.
#[derive(Clone, Copy, Debug)]
pub struct Attribute {
    /// Its name.
    pub name: &'static str,
    /// Floats.
    pub size: u32,
    /// The first primary attribute register.
    pub register: u32,
}

/// A uniform of a [`Program`]'s vertex program: `size` floats at sa`at` up.
#[derive(Clone, Copy, Debug)]
pub struct Uniform {
    /// Its name.
    pub name: &'static str,
    /// The first secondary attribute register.
    pub at: u32,
    /// Floats.
    pub size: u32,
}

/// A program, as the caller compiled it (`exynos_5410_usc`): the vertex program reads its
/// attributes in the primary attributes and its uniforms in the secondary ones, writes the
/// position in clip space to o0..o3 and the `varyings` after it; the pixel program reads the
/// varyings iterated into the primary attributes, sampler *j*'s state at sa4*j*, and leaves
/// the colour packed in pa0.
#[derive(Debug)]
pub struct Program {
    /// The vertex program's core.
    pub vertex: Code<'static>,
    /// The pixel program's.
    pub pixel: Code<'static>,
    /// The vertex's attributes, in their order in a vertex.
    pub attributes: &'static [Attribute],
    /// The varyings' dimensions (2 to 4 each).
    pub varyings: &'static [u8],
    /// The vertex program's uniforms.
    pub uniforms: &'static [Uniform],
    /// The pixel program's samplers, by their state's place.
    pub samplers: &'static [&'static str],
}

impl Program {
    fn attribute(&self, name: &str) -> Option<usize> {
        self.attributes.iter().position(|a| a.name == name)
    }

    /// Words a vertex.
    fn stride(&self) -> u32 {
        self.attributes.iter().map(|a| a.size).sum()
    }

    /// Where attribute `k` is in a vertex, in words.
    fn offset(&self, k: usize) -> u32 {
        self.attributes[..k].iter().map(|a| a.size).sum()
    }
}

/// A [`Program`] in GPU memory ([`Gpu::shaders`]).
#[derive(Clone, Copy, Debug)]
pub struct Shaders {
    program: &'static Program,
    vertex: VertexProgram,
    /// By [`Blend::ALL`].
    pixel: [PixelShader; 3],
    elements: [Element; MAX_ATTRIBUTES],
}

/// A texture of a frame ([`Frame::texture_at`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Texture(SgxTexture);

/// A mesh of a frame ([`Frame::mesh`]): its vertices in the frame's memory.
#[derive(Clone, Copy, Debug)]
pub struct Mesh {
    shaders: Shaders,
    vertices: Buffer,
    count: u32,
}

/// What an [`Output`] is kept by: the destination's address, size and stride, the
/// background's address.
type OutputKey = (u32, u32, u32, u32, u32);

/// The GPU, started.
pub struct Gpu {
    base: gpu::Gpu,
    /// The device virtual address of `soc::DRAM_BASE`: all of DRAM is mapped there.
    dram: u32,
    target: Option<Target>,
    targets: Vec<((u32, u32), RenderTarget)>,
    outputs: Vec<(OutputKey, Output)>,
    /// Where the GPU's memory stood before the first of `targets` and `outputs` was made: what
    /// [`forget`](Self::forget) hands back.
    kept_from: Option<sgx_mem::Mark>,
    arena: Arena,
    /// The TA's and the render's status words.
    status: Buffer,
    /// 0, 1, 2, ... [`PIECE`] − 1, two a word.
    indices: Buffer,
    /// A page of texels of the frame's clear colour, the first render's background (32 x 32,
    /// lines 128 bytes apart: with an 8 x 8 texture, lines 32 bytes apart, the background
    /// object read rows of zeroes past it, measured; the whole page holds the colour).
    clear: Buffer,
    renders: u32,
    mct: Mct,
}

impl Gpu {
    /// The GPU started as [`gpu::Gpu::start_with`] starts it (`blobs`, `pixel_event`, `size`
    /// bytes of DRAM at `region` for its memory, `pages` for its page tables: some 520 with
    /// all of DRAM mapped), then all of DRAM mapped into its address space.
    pub fn start(
        blobs: &Blobs,
        pixel_event: &'static [u8],
        region: u32,
        size: u32,
        pages: &'static mut [Page],
    ) -> Result<Gpu, Error> {
        let mut base = gpu::Gpu::start_with(blobs, pixel_event, region, size, pages, PB_SIZE)?;
        let memory = &mut base.memory;
        let dram = memory.map_physical(
            GENERAL_HEAP,
            soc::DRAM_BASE as u32,
            (soc::DRAM_NS_END - soc::DRAM_BASE) as u32,
            sgx_mem::CONSISTENT,
        )?;
        let arena = Arena::new(memory, &ARENA, sgx_mem::CONSISTENT)?;
        let status = memory.alloc(GENERAL_HEAP, 8, 0x10, sgx_mem::CONSISTENT)?;
        let indices = memory.alloc(GENERAL_HEAP, (2 * PIECE).next_multiple_of(4), 16, sgx_mem::PLAIN)?;
        for i in 0..PIECE.div_ceil(2) {
            indices.write(4 * i, (2 * i) | ((2 * i + 1) << 16));
        }
        let clear = memory.alloc(GENERAL_HEAP, 0x1000, 0x1000, sgx_mem::CONSISTENT)?;
        base.mapped();
        Ok(Gpu {
            base,
            dram: dram.va,
            target: None,
            targets: Vec::new(),
            outputs: Vec::new(),
            kept_from: None,
            arena,
            status,
            indices,
            clear,
            renders: 0,
            mct: Mct::new(),
        })
    }

    /// Bytes of the GPU's own memory in use.
    pub fn used(&self) -> u32 {
        self.base.used()
    }

    /// GPU interrupts taken since the start.
    pub fn interrupts(&self) -> u32 {
        self.base.interrupts()
    }

    /// Where the GPU sees `address` (in DRAM).
    fn device(&self, address: usize) -> Option<u32> {
        (soc::DRAM_BASE..soc::DRAM_NS_END)
            .contains(&address)
            .then(|| self.dram + (address - soc::DRAM_BASE) as u32)
    }

    /// `program` in GPU memory: its vertex program, and its pixel program once for each
    /// [`Blend`].
    pub fn shaders(&mut self, program: &'static Program) -> Result<Shaders, Error> {
        // (below the kept targets and outputs: they go back to where memory stood before them)
        self.forget()?;
        let n = program.attributes.len();
        if n == 0
            || n > MAX_ATTRIBUTES
            || program.samplers.len() > MAX_SAMPLERS
            || program.uniforms.iter().any(|u| (u.at + u.size) as usize > MAX_UNIFORM_WORDS)
        {
            return Err(Error::Program);
        }
        let memory = &mut self.base.memory;
        let vertex = VertexProgram::new(memory, program.vertex.words, program.vertex.temps)?;
        let mut pixel = [None; 3];
        for (slot, blend) in pixel.iter_mut().zip(Blend::ALL) {
            *slot = Some(PixelShader::blended(
                memory,
                program.pixel.words,
                program.pixel.temps,
                program.varyings,
                blend.sgx(),
            )?);
        }
        let mut elements = [Element { offset: 0, size: 1, register: 0 }; MAX_ATTRIBUTES];
        for (k, a) in program.attributes.iter().enumerate() {
            elements[k] = Element { offset: program.offset(k), size: a.size, register: a.register };
        }
        self.base.mapped();
        Ok(Shaders { program, vertex, pixel: pixel.map(|p| p.expect("made")), elements })
    }

    /// Frames are drawn into `target` from now on.
    ///
    /// # Safety
    ///
    /// The target is memory the GPU may write while a frame renders (no one else's), and
    /// nothing in the CPU's caches of it is written back over what the GPU writes.
    pub unsafe fn set_target(&mut self, target: Target) -> Result<(), Error> {
        let bytes = target.stride.checked_mul(target.height).ok_or(Error::BadTarget)?;
        let good = target.width > 0
            && target.height > 0
            && target.width <= 4096
            && target.height <= 4096
            && target.address.is_multiple_of(4)
            && target.stride.is_multiple_of(8)
            && target.stride >= 4 * target.width
            && self.device(target.address).is_some()
            && self.device(target.address + bytes - 1).is_some();
        if !good {
            return Err(Error::BadTarget);
        }
        self.target = Some(target);
        Ok(())
    }

    /// The target set.
    pub fn target(&self) -> Option<Target> {
        self.target
    }

    /// A frame of `area` of the target, cleared to `clear` (0xAARRGGBB).
    pub fn frame(&mut self, area: Area, clear: u32) -> Frame<'_> {
        let error = match self.target {
            Some(t) if area.width > 0 && area.height > 0 && area.x + area.width <= t.width && area.y + area.height <= t.height => None,
            _ => Some(Error::BadArea),
        };
        self.arena.reset();
        Frame { gpu: self, area, clear, partial: false, draws: Vec::new(), error }
    }

    /// Nothing runs after [`Frame::start`] returns: no time.
    pub fn finish(&mut self) -> Result<Times, Error> {
        Ok(Times::default())
    }

    /// Its clocks stopped (standby; [`sgx::clocks_off`]): no frame until [`power_up`]. Every
    /// render was waited for, so the GPU is idle; its state stays (the domain is on).
    ///
    /// [`power_up`]: Self::power_up
    pub fn power_down(&mut self) -> Result<(), Error> {
        sgx::clocks_off();
        Ok(())
    }

    /// Its clocks running again after [`power_down`](Self::power_down).
    pub fn power_up(&mut self) -> Result<(), Error> {
        sgx::start_vpll().map_err(gpu::Error::from)?;
        sgx::clocks_on();
        Ok(())
    }

    /// The render target for an area of `width` x `height` and the output into `surface` over
    /// `background`, kept or made: all those kept dropped first ([`forget`](Self::forget)) if
    /// one is needed past [`TARGETS`] or [`OUTPUTS`].
    fn target_output(&mut self, surface: Surface, background: &SgxTexture) -> Result<(usize, usize), Error> {
        let size = (surface.width, surface.height);
        let key = (surface.va, surface.width, surface.height, surface.stride, background.va);
        let new_target = !self.targets.iter().any(|(s, _)| *s == size);
        let new_output = !self.outputs.iter().any(|(o, _)| *o == key);
        if (new_target && self.targets.len() == TARGETS) || (new_output && self.outputs.len() == OUTPUTS) {
            self.forget()?;
        }
        if self.kept_from.is_none() {
            self.kept_from = Some(self.base.memory.mark());
        }
        let t = self.render_target(size.0, size.1)?;
        let o = self.output(t, surface, background)?;
        Ok((t, o))
    }

    /// The kept render targets cleaned up by the microkernel and the outputs dropped, their
    /// memory handed back (each render was waited for: the GPU uses none of it). If a cleanup
    /// fails, the memory stays as it is (none of it is used again).
    fn forget(&mut self) -> Result<(), Error> {
        let mut failed = None;
        for (_, target) in self.targets.drain(..) {
            if let Err(e) = sgx_render::destroy_target(&self.base.uk, target) {
                failed.get_or_insert(e);
            }
        }
        self.outputs.clear();
        let Some(mark) = self.kept_from.take() else {
            return Ok(());
        };
        if let Some(e) = failed {
            return Err(Error::Cleanup(e));
        }
        self.base.memory.release(mark);
        // (the pages unmapped; what is made there next is new at addresses the GPU read)
        self.base.mapped();
        self.base.uk.owe_cache_control(sgx_uk::CC_INVAL_DATA);
        Ok(())
    }

    /// The render target for an area of `width` x `height`: kept, or made.
    fn render_target(&mut self, width: u32, height: u32) -> Result<usize, Error> {
        if let Some(k) = self.targets.iter().position(|(size, _)| *size == (width, height)) {
            return Ok(k);
        }
        if self.targets.len() == TARGETS {
            return Err(Error::TooMany);
        }
        let target = sgx_render::create_target(&mut self.base.memory, &self.base.context, width, height)?;
        self.base.mapped();
        self.targets.push(((width, height), target));
        Ok(self.targets.len() - 1)
    }

    /// The output into `surface` over `background` for render target `t`: kept, or made.
    fn output(&mut self, t: usize, surface: Surface, background: &SgxTexture) -> Result<usize, Error> {
        let key = (surface.va, surface.width, surface.height, surface.stride, background.va);
        if let Some(k) = self.outputs.iter().position(|(o, _)| *o == key) {
            return Ok(k);
        }
        if self.outputs.len() == OUTPUTS {
            return Err(Error::TooMany);
        }
        let base = &mut self.base;
        let output = Output::with_background(
            &mut Packed::new(&mut base.memory),
            &base.programs,
            &self.targets[t].1,
            background,
            &surface,
            base.pixel_event,
        )?;
        base.mapped();
        self.outputs.push((key, output));
        Ok(self.outputs.len() - 1)
    }

    /// One render of `meshes` into `surface` over `background`, waited for.
    fn render(
        &mut self,
        surface: Surface,
        background: &SgxTexture,
        meshes: &[SgxMesh],
        partial: bool,
    ) -> Result<u64, Error> {
        let (t, o) = self.target_output(surface, background)?;
        let mut scene = Scene::new(&mut self.arena, &self.base.programs, &self.outputs[o].1, meshes)?;
        scene.skip_empty = partial;
        // (the frame's memory, the clear's texels and the caller's textures are new at
        // addresses the GPU may have read before)
        self.base.uk.owe_cache_control(sgx_uk::CC_INVAL_DATA);
        self.renders = self.renders.wrapping_add(1);
        let n = self.renders & 0xFF_FFFF;
        let status = Status {
            ta: (self.status.va, 0x7A00_0000 | n),
            render: (self.status.va + 4, 0x3D00_0000 | n),
        };
        cpu::dsb();
        let begin = self.mct.micros();
        sgx_render::kick(&self.base.uk, &self.base.context, &self.targets[t].1, &scene, status, None)?;
        sgx_render::wait(&self.status, 4, 0x3D00_0000 | n, RENDER_TIMEOUT_US).ok_or(Error::Timeout)?;
        Ok(self.mct.micros() - begin)
    }
}

/// A draw of a frame, as kept until the frame renders.
struct Kept {
    shaders: Shaders,
    vertices: Buffer,
    count: u32,
    uniforms: [u32; MAX_UNIFORM_WORDS],
    textures: [SgxTexture; MAX_SAMPLERS],
    blend: Blend,
    depth: Depth,
}

/// The draws of a frame ([`Gpu::frame`]).
pub struct Frame<'g> {
    gpu: &'g mut Gpu,
    area: Area,
    clear: u32,
    /// Only the blocks its primitives reach are rendered ([`Frame::only`]).
    partial: bool,
    draws: Vec<Kept>,
    error: Option<Error>,
}

impl<'g> Frame<'g> {
    /// A mesh of `shaders`' program for this frame: its vertices written into the frame's
    /// memory.
    pub fn mesh(&mut self, shaders: &Shaders) -> MeshBuilder<'_> {
        MeshBuilder { arena: &mut self.gpu.arena, shaders: *shaders, vertices: None, set: 0, error: None }
    }

    /// A texture of `width` x `height` texels at `texels` (in DRAM), lines `stride` bytes
    /// apart, for this frame.
    ///
    /// # Safety
    ///
    /// The texels are out of the CPU's caches, and unchanged until [`start`](Self::start)
    /// returns.
    pub unsafe fn texture_at(
        &mut self,
        texels: usize,
        width: usize,
        height: usize,
        stride: usize,
        format: TexelFormat,
        filter: Filter,
    ) -> Result<Texture, Error> {
        let bytes = stride.checked_mul(height).ok_or(Error::BadTexels)?;
        let va = match self.gpu.device(texels) {
            Some(va)
                if width > 0
                    && height > 0
                    && width <= 4096
                    && height <= 4096
                    && texels.is_multiple_of(4)
                    && stride.is_multiple_of(4)
                    && stride >= width * format.bytes() as usize
                    && stride < 1 << 17
                    && self.gpu.device(texels + bytes - 1).is_some() =>
            {
                va
            }
            _ => return Err(Error::BadTexels),
        };
        let filter = match filter {
            Filter::Nearest => sgx_render::Filter::Nearest,
            Filter::Bilinear => sgx_render::Filter::Linear,
        };
        Ok(Texture(SgxTexture {
            va,
            width: width as u32,
            height: height as u32,
            format,
            layout: TexelLayout::Strided { stride: stride as u32 },
            mag: filter,
            min: sgx_render::Filter::Nearest,
            mip: None,
            wrap_s: Wrap::ClampToEdge,
            wrap_t: Wrap::ClampToEdge,
        }))
    }

    /// A draw of `mesh`, set by the [`Draw`]'s calls, added when it goes.
    pub fn draw<'f>(&'f mut self, mesh: &Mesh) -> Draw<'f, 'g> {
        Draw {
            frame: self,
            kept: Some(Kept {
                shaders: mesh.shaders,
                vertices: mesh.vertices,
                count: mesh.count,
                uniforms: [0; MAX_UNIFORM_WORDS],
                textures: [SgxTexture {
                    va: 0,
                    width: 1,
                    height: 1,
                    format: TexelFormat::Bgra8888,
                    layout: TexelLayout::Twiddled,
                    mag: sgx_render::Filter::Nearest,
                    min: sgx_render::Filter::Nearest,
                    mip: None,
                    wrap_s: Wrap::ClampToEdge,
                    wrap_t: Wrap::ClampToEdge,
                }; MAX_SAMPLERS],
                blend: Blend::Off,
                depth: Depth::OFF,
            }),
            textures: 0,
        }
    }

    /// Renders only the blocks of [`BLOCK`] pixels its primitives reach: the rest of the area
    /// stays as the target has it ([`Scene::skip_empty`]). The caller keeps its primitives
    /// inside the blocks it means to render (they are binned by where they are, with the
    /// viewport's half pixel: inside a block starting at `b`, from `b + 0.5`), and covers each
    /// of those blocks with one (a block nothing reaches is left alone). `keep` is the Mali's
    /// (which tiles): not needed here.
    pub fn only(&mut self, _keep: impl Fn(usize) -> bool) {
        self.partial = true;
    }

    /// Renders the frame and waits for it: what it drew is in the target after. A frame of no
    /// draws leaves the area as it was.
    pub fn start(self) -> Result<Times, Error> {
        let Frame { gpu, area, clear, partial, draws, error } = self;
        if let Some(e) = error {
            return Err(e);
        }
        if draws.is_empty() {
            return Ok(Times::default());
        }
        let begin = gpu.mct.micros();
        let target = gpu.target.ok_or(Error::BadTarget)?;
        let (w, h) = (area.width as u32, area.height as u32);
        let at = target.address + area.y * target.stride + area.x * 4;
        let surface = Surface { va: gpu.device(at).ok_or(Error::BadTarget)?, width: w, height: h, stride: target.stride as u32 };
        // the first render over the clear colour, the next ones over what it left
        if gpu.clear.read(0) != clear || gpu.clear.read(0xFFC) != clear {
            gpu.clear.fill(clear);
        }
        let cleared = SgxTexture {
            va: gpu.clear.va,
            width: 32,
            height: 32,
            format: TexelFormat::Bgra8888,
            layout: TexelLayout::Strided { stride: 128 },
            mag: sgx_render::Filter::Nearest,
            min: sgx_render::Filter::Nearest,
            mip: None,
            wrap_s: Wrap::ClampToEdge,
            wrap_t: Wrap::ClampToEdge,
        };
        // (with its alpha: the PBE writes all four bytes, the blends compute alpha from it)
        let loaded = SgxTexture {
            va: surface.va,
            width: w,
            height: h,
            format: TexelFormat::Bgra8888,
            layout: TexelLayout::Strided { stride: surface.stride },
            ..cleared
        };
        // each draw's pieces: vertices and indices of at most PIECE vertices
        let mut pieces: Vec<(usize, VertexBuffer, IndexBuffer)> = Vec::new();
        for (d, k) in draws.iter().enumerate() {
            let stride = k.shaders.program.stride();
            let mut from = 0;
            while from < k.count {
                let n = (k.count - from).min(PIECE);
                let offset = from * stride * 4;
                let vertices = Buffer { va: k.vertices.va + offset, pa: k.vertices.pa + offset, size: n * stride * 4 };
                let indices = Buffer { size: (2 * n).next_multiple_of(4), ..gpu.indices };
                pieces.push((
                    d,
                    VertexBuffer { buffer: vertices, stride, count: n },
                    IndexBuffer { buffer: indices, count: n, max: (n - 1) as u16 },
                ));
                from += n;
            }
        }
        // (half a pixel up and left: the SGX takes a pixel at its top left corner, GL at its
        // centre; measured by the player's self-test, texels across a 1280-texel line)
        let viewport = Viewport { x: -0.5, y: -0.5, width: w as f32, height: h as f32, near: 0.0, far: 1.0 };
        let meshes: Vec<SgxMesh> = pieces
            .iter()
            .map(|(d, vertices, indices)| {
                let k = &draws[*d];
                let program = k.shaders.program;
                let blend = Blend::ALL.iter().position(|b| *b == k.blend).expect("one of them");
                let uniform_words = program.uniforms.iter().map(|u| u.at + u.size).max().unwrap_or(0) as usize;
                SgxMesh {
                    vertices: &[],
                    indices: &[],
                    shading: Shading::Gouraud,
                    viewport: Some(viewport),
                    depth: k.depth,
                    transform: None,
                    colour: None,
                    texture: None,
                    modulate: false,
                    own: None,
                    vertex: Some(OwnVertex { program: k.shaders.vertex, uniforms: &k.uniforms[..uniform_words] }),
                    cull: Cull::None,
                    layout: Some(Layout {
                        words: &[],
                        stride: vertices.stride,
                        elements: &k.shaders.elements[..program.attributes.len()],
                    }),
                    pixel: Some(OwnPixelProgram {
                        shader: k.shaders.pixel[blend],
                        textures: &k.textures[..program.samplers.len()],
                        uniforms: &[],
                    }),
                    buffers: Some(Buffers { vertices, indices }),
                }
            })
            .collect();
        let built = gpu.mct.micros();
        {
            use core::sync::atomic::Ordering::Relaxed;
            STATS[0].fetch_add(1, Relaxed);
            STATS[1].fetch_add(meshes.len().div_ceil(MAX_MESHES) as u32, Relaxed);
            STATS[2].fetch_add(meshes.len() as u32, Relaxed);
            STATS[3].fetch_add(w * h, Relaxed);
        }
        let mut rendering = 0;
        for (n, scene) in meshes.chunks(MAX_MESHES).enumerate() {
            let background = if n == 0 { &cleared } else { &loaded };
            rendering += gpu.render(surface, background, scene, partial)?;
        }
        let total = gpu.mct.micros() - begin;
        Ok(Times { gp_us: built - begin, pps_us: rendering, total_us: total, clean_us: 0, clean_bytes: 0 })
    }

    /// As [`start`](Self::start).
    pub fn show(self) -> Result<Times, Error> {
        self.start()
    }
}

/// A mesh being put together ([`Frame::mesh`]).
pub struct MeshBuilder<'a> {
    arena: &'a mut Arena,
    shaders: Shaders,
    /// The vertices' words in the frame's memory, and how many vertices.
    vertices: Option<(Buffer, usize)>,
    /// The attributes written (bit k: attribute k).
    set: u32,
    error: Option<Error>,
}

impl MeshBuilder<'_> {
    /// Room for `count` vertices, the first time.
    fn room(&mut self, count: usize) -> Option<Buffer> {
        match self.vertices {
            Some((_, n)) if n != count => {
                self.error = Some(Error::VertexCounts);
                None
            }
            Some((b, _)) => Some(b),
            None => {
                let bytes = count as u32 * self.shaders.program.stride() * 4;
                match self.arena.alloc_unzeroed(GENERAL_HEAP, bytes.max(4), 16) {
                    Ok(b) => {
                        self.vertices = Some((b, count));
                        Some(b)
                    }
                    Err(e) => {
                        self.error = Some(e.into());
                        None
                    }
                }
            }
        }
    }

    /// Writes attribute `name`'s values from `data` into the vertices.
    fn put<const N: usize>(&mut self, name: &'static str, data: &[[f32; N]]) {
        if self.error.is_some() {
            return;
        }
        let program = self.shaders.program;
        let Some(k) = program.attribute(name) else {
            self.error = Some(Error::UnknownAttribute(name));
            return;
        };
        if program.attributes[k].size as usize != N {
            self.error = Some(Error::VertexCounts);
            return;
        }
        let Some(buffer) = self.room(data.len()) else { return };
        let (stride, offset) = (program.stride() as usize, program.offset(k) as usize);
        // SAFETY: this frame's memory, `size / 4` words in the uncached view, which no render
        // uses until the frame starts; this the only reference to it.
        let words = unsafe { core::slice::from_raw_parts_mut(buffer.words_ptr(), buffer.size as usize / 4) };
        for (v, values) in data.iter().enumerate() {
            let at = v * stride + offset;
            for (w, x) in words[at..at + N].iter_mut().zip(values) {
                *w = x.to_bits();
            }
        }
        self.set |= 1 << k;
    }

    /// The attribute `name`'s values, a vertex each. Copied: `data` is free after.
    pub fn attribute<const N: usize>(mut self, name: &'static str, data: &[[f32; N]]) -> Self {
        self.put(name, data);
        self
    }

    /// As [`attribute`](Self::attribute), the `count` values written by `fill`.
    pub fn attribute_with<const N: usize>(mut self, name: &'static str, count: usize, fill: impl FnOnce(&mut [[f32; N]])) -> Self {
        if self.error.is_none() {
            let mut data = alloc::vec![[0.0; N]; count];
            fill(&mut data);
            self.put(name, &data);
        }
        self
    }

    /// The mesh: every attribute of the program given, whole triangles.
    pub fn build(self) -> Result<Mesh, Error> {
        if let Some(e) = self.error {
            return Err(e);
        }
        let program = self.shaders.program;
        if let Some(missing) = program.attributes.iter().enumerate().find(|(k, _)| self.set & 1 << k == 0) {
            return Err(Error::MissingAttribute(missing.1.name));
        }
        let (vertices, count) = self.vertices.ok_or(Error::NotTriangles)?;
        if count == 0 || !count.is_multiple_of(3) {
            return Err(Error::NotTriangles);
        }
        Ok(Mesh { shaders: self.shaders, vertices, count: count as u32 })
    }
}

/// A draw being set ([`Frame::draw`]): added to the frame when it goes.
pub struct Draw<'f, 'g> {
    frame: &'f mut Frame<'g>,
    kept: Option<Kept>,
    /// The samplers given (bit j: sampler j).
    textures: u32,
}

impl Draw<'_, '_> {
    fn fail(&mut self, error: Error) {
        self.frame.error.get_or_insert(error);
        self.kept = None;
    }

    /// Sets the uniform `name` of the vertex program: an `f32` or `[f32; N]`.
    pub fn uniform<T: Floats + ?Sized>(mut self, name: &'static str, value: &T) -> Self {
        let Some(kept) = self.kept.as_mut() else { return self };
        let values = value.floats();
        match kept.shaders.program.uniforms.iter().find(|u| u.name == name) {
            Some(u) if u.size as usize == values.len() => {
                for (k, x) in values.iter().enumerate() {
                    kept.uniforms[u.at as usize + k] = x.to_bits();
                }
            }
            Some(u) => {
                let e = Error::UniformSize { name, want: u.size as usize, got: values.len() };
                self.fail(e);
            }
            None => self.fail(Error::UnknownUniform(name)),
        }
        self
    }

    /// The texture sampler `name` samples.
    pub fn texture(mut self, name: &'static str, texture: &Texture) -> Self {
        let Some(kept) = self.kept.as_mut() else { return self };
        match kept.shaders.program.samplers.iter().position(|s| *s == name) {
            Some(j) => {
                kept.textures[j] = texture.0;
                self.textures |= 1 << j;
            }
            None => self.fail(Error::UnknownSampler(name)),
        }
        self
    }

    /// How its colours meet what is there.
    pub fn blend(mut self, blend: Blend) -> Self {
        if let Some(kept) = self.kept.as_mut() {
            kept.blend = blend;
        }
        self
    }

    /// How its pixels meet the depth the ISP keeps for the render (on chip; each render
    /// starts from the background's 1.0): the vertex program's third output (z, 0 to 1 in
    /// clip space) against it. [`Depth::OFF`] unless set. An opaque draw (no blend) that
    /// writes depth hides what a later draw puts behind it, and the ISP runs no pixel
    /// program for what it hides, the ones drawn before it included.
    pub fn depth(mut self, depth: Depth) -> Self {
        if let Some(kept) = self.kept.as_mut() {
            kept.depth = depth;
        }
        self
    }
}

impl Drop for Draw<'_, '_> {
    fn drop(&mut self) {
        let Some(kept) = self.kept.take() else { return };
        let samplers = kept.shaders.program.samplers;
        if let Some(j) = (0..samplers.len()).find(|j| self.textures & 1 << j == 0) {
            self.frame.error.get_or_insert(Error::MissingTexture(samplers[j]));
            return;
        }
        self.frame.draws.push(kept);
    }
}
