//! Textures (G3, `docs/PLAN.md`): texel formats, the twiddled and strided layouts, filtering,
//! wrap modes and mipmaps, each a rectangle on the screen whose pixels sample a texture of
//! this module's own through `sgx_render::Texture`'s TAG words. The pixel program
//! (`compiled.rs`'s `tex_pixel`) writes the sampled word as it comes back, so the check sees
//! what the TAG gives: for every format, four bytes, red first.
//!
//! The check is a model of the TAG's sampling ([`expected`]): the coordinates at the pixel's
//! top left corner (where the iterators sample), linear across the rectangle (w is 1); the
//! nearest texel, or the four nearest weighted in 64ths, under the wrap modes; the mip level
//! from the rectangle's scale, two levels blended in 64ths. The coordinates are offset by half
//! a pixel's step, so that no pixel samples on a texel's edge.

use exynos_5410_rs::drivers::sgx_mem::{self, Buffer, Memory};
use exynos_5410_rs::drivers::sgx_mmu::GENERAL_HEAP;
use exynos_5410_rs::drivers::sgx_render::{
    self, Cull, Depth, Filter, Mesh, OwnPixelProgram, OwnVertex, PixelShader, Shading, TexelFormat, TexelLayout,
    Texture, Vertex, VertexProgram, Wrap,
};

use crate::cube::VIEWPORT;

/// What a texture holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Content {
    /// A colour of its own at each texel ([`hash`]).
    Hash,
    /// Every level one colour ([`LEVEL_COLOURS`]).
    Levels,
}

/// A texture of the tests: its size, format, layout (strided: lines this many bytes apart;
/// else twiddled) and content.
pub struct Spec {
    pub width: u32,
    pub height: u32,
    pub format: TexelFormat,
    pub stride: Option<u32>,
    pub content: Content,
}

impl Spec {
    /// Mip levels: every one down to 1 × 1 for [`Content::Levels`], else 1.
    fn levels(&self) -> u32 {
        if self.content == Content::Levels { self.width.max(self.height).trailing_zeros() + 1 } else { 1 }
    }

    fn bytes(&self) -> u32 {
        match self.stride {
            Some(stride) => stride * self.height,
            None => sgx_render::level_offset(self.levels(), self.width, self.height) * self.format.bytes(),
        }
    }
}

const fn spec(width: u32, height: u32, format: TexelFormat) -> Spec {
    Spec { width, height, format, stride: None, content: Content::Hash }
}

/// The textures.
pub const TEXTURES: [Spec; 9] = [
    spec(64, 64, TexelFormat::Rgba8888),
    spec(64, 64, TexelFormat::Bgra8888),
    spec(64, 64, TexelFormat::Rgb565),
    spec(32, 32, TexelFormat::Argb1555),
    spec(32, 32, TexelFormat::Argb4444),
    spec(64, 16, TexelFormat::Rgba8888),
    Spec { width: 50, height: 30, format: TexelFormat::Rgba8888, stride: Some(256), content: Content::Hash },
    spec(8, 8, TexelFormat::Rgba8888),
    Spec { width: 128, height: 128, format: TexelFormat::Rgba8888, stride: None, content: Content::Levels },
];

/// Each mip level's colour, red first (level 0 up).
pub const LEVEL_COLOURS: [[u8; 4]; 8] = [
    [255, 0, 0, 255],
    [0, 255, 0, 255],
    [0, 0, 255, 255],
    [255, 255, 0, 255],
    [0, 255, 255, 255],
    [255, 0, 255, 255],
    [128, 128, 128, 255],
    [255, 255, 255, 255],
];

/// Texel (`x`, `y`)'s colour, red, green, blue, alpha: a hash, so that neighbours differ and
/// a misplaced texel shows.
pub fn hash(x: u32, y: u32) -> [u8; 4] {
    let mut h = x.wrapping_mul(0x9E37_79B1) ^ y.wrapping_mul(0x85EB_CA77) ^ 0x2545_F491;
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^= h >> 12;
    h.to_le_bytes()
}

/// `rgba` as `format` stores it: its bits (16 or 32), the high bits of each channel.
fn encode(format: TexelFormat, [r, g, b, a]: [u8; 4]) -> u32 {
    let (r, g, b, a) = (r as u32, g as u32, b as u32, a as u32);
    match format {
        TexelFormat::Rgba8888 => r | g << 8 | b << 16 | a << 24,
        TexelFormat::Bgra8888 | TexelFormat::Xrgb8888 => b | g << 8 | r << 16 | a << 24,
        TexelFormat::Rgb565 => (r >> 3) << 11 | (g >> 2) << 5 | b >> 3,
        TexelFormat::Argb1555 => (a >> 7) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | b >> 3,
        TexelFormat::Argb4444 => (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | b >> 4,
    }
}

/// A channel of `n` bits widened to 8 by repeating its high bits.
fn widen(v: u32, n: u32) -> u8 {
    let mut out = 0;
    let mut shift = 8i32 - n as i32;
    while shift > -(n as i32) {
        out |= if shift >= 0 { v << shift } else { v >> -shift };
        shift -= n as i32;
    }
    out as u8
}

/// What sampling `rgba` stored as `format` should give: red, green, blue, alpha, each channel
/// widened to 8 bits.
pub fn stored(format: TexelFormat, rgba: [u8; 4]) -> [u8; 4] {
    let t = encode(format, rgba);
    match format {
        TexelFormat::Rgba8888 | TexelFormat::Bgra8888 | TexelFormat::Xrgb8888 => rgba,
        TexelFormat::Rgb565 => [widen(t >> 11, 5), widen(t >> 5 & 0x3F, 6), widen(t & 0x1F, 5), 255],
        TexelFormat::Argb1555 => {
            [widen(t >> 10 & 0x1F, 5), widen(t >> 5 & 0x1F, 5), widen(t & 0x1F, 5), if t >> 15 == 1 { 255 } else { 0 }]
        }
        TexelFormat::Argb4444 => [widen(t >> 8 & 0xF, 4), widen(t >> 4 & 0xF, 4), widen(t & 0xF, 4), widen(t >> 12, 4)],
    }
}

/// Texel (`x`, `y`) of `spec`'s level `level`.
fn texel(spec: &Spec, level: u32, x: u32, y: u32) -> [u8; 4] {
    match spec.content {
        Content::Hash => hash(x, y),
        Content::Levels => LEVEL_COLOURS[level as usize],
    }
}

/// Writes `spec`'s texels into `buffer`, laid out as the TAG reads them.
fn fill(buffer: &Buffer, spec: &Spec) {
    let bytes = spec.format.bytes();
    let put = |offset: u32, value: u32| {
        if bytes == 4 {
            buffer.write(offset, value);
        } else {
            let word = offset & !3;
            let shift = 8 * (offset & 2);
            buffer.write(word, buffer.read(word) & !(0xFFFF << shift) | value << shift);
        }
    };
    if let Some(stride) = spec.stride {
        for y in 0..spec.height {
            for x in 0..spec.width {
                put(y * stride + bytes * x, encode(spec.format, texel(spec, 0, x, y)));
            }
        }
        return;
    }
    for level in 0..spec.levels() {
        let (w, h) = ((spec.width >> level).max(1), (spec.height >> level).max(1));
        let base = sgx_render::level_offset(level, spec.width, spec.height) * bytes;
        for y in 0..h {
            for x in 0..w {
                put(base + bytes * sgx_render::twiddled(x, y, w, h), encode(spec.format, texel(spec, level, x, y)));
            }
        }
    }
}

/// A rectangle of a test: its corners in pixels (left, top, right, bottom) and the texture
/// coordinates at them (u at the left and right, v at the top and bottom).
#[derive(Clone, Copy)]
pub struct Rect {
    pub pixels: [f32; 4],
    pub uv: [f32; 4],
}

/// A test: a rectangle sampling texture `texture` of [`TEXTURES`] so.
pub struct Test {
    pub name: &'static str,
    pub texture: usize,
    pub rect: Rect,
    pub mag: Filter,
    pub min: Filter,
    pub mip: Option<Filter>,
    pub wrap: [Wrap; 2],
}

/// A rectangle at (`x`, `y`), `w` × `h` pixels, over `[u0, u1] × [v0, v1]`, shifted by half a
/// pixel's step.
const fn rect(x: f32, y: f32, w: f32, h: f32, u0: f32, u1: f32, v0: f32, v1: f32) -> Rect {
    let (du, dv) = (0.5 * (u1 - u0) / w, 0.5 * (v1 - v0) / h);
    Rect { pixels: [x, y, x + w, y + h], uv: [u0 + du, u1 + du, v0 + dv, v1 + dv] }
}

const N: Filter = Filter::Nearest;
const L: Filter = Filter::Linear;
const CLAMP: [Wrap; 2] = [Wrap::ClampToEdge, Wrap::ClampToEdge];

const fn nearest(name: &'static str, texture: usize, rect: Rect) -> Test {
    Test { name, texture, rect, mag: N, min: N, mip: None, wrap: CLAMP }
}

/// The formats, layouts, filtering and wrap modes: one scene.
pub const TESTS: [Test; 11] = [
    nearest("RGBA8888 twiddled 64 x 64", 0, rect(40.0, 40.0, 256.0, 256.0, 0.0, 1.0, 0.0, 1.0)),
    nearest("BGRA8888 twiddled 64 x 64", 1, rect(320.0, 40.0, 256.0, 256.0, 0.0, 1.0, 0.0, 1.0)),
    nearest("RGB565 twiddled 64 x 64", 2, rect(600.0, 40.0, 256.0, 256.0, 0.0, 1.0, 0.0, 1.0)),
    nearest("ARGB1555 twiddled 32 x 32", 3, rect(40.0, 320.0, 256.0, 256.0, 0.0, 1.0, 0.0, 1.0)),
    nearest("ARGB4444 twiddled 32 x 32", 4, rect(320.0, 320.0, 256.0, 256.0, 0.0, 1.0, 0.0, 1.0)),
    nearest("RGBA8888 twiddled 64 x 16", 5, rect(600.0, 320.0, 256.0, 96.0, 0.0, 1.0, 0.0, 1.0)),
    nearest("RGBA8888 strided 50 x 30, stride 256", 6, rect(600.0, 440.0, 200.0, 120.0, 0.0, 1.0, 0.0, 1.0)),
    Test {
        name: "bilinear, 8 x 8 magnified 64 times",
        texture: 7,
        rect: rect(40.0, 600.0, 512.0, 512.0, 0.0, 1.0, 0.0, 1.0),
        mag: L,
        min: L,
        mip: None,
        wrap: CLAMP,
    },
    Test {
        name: "repeat across, mirrored repeat down",
        texture: 7,
        rect: rect(600.0, 600.0, 440.0, 440.0, -1.25, 2.25, -1.25, 2.25),
        mag: N,
        min: N,
        mip: None,
        wrap: [Wrap::Repeat, Wrap::MirroredRepeat],
    },
    Test {
        name: "mirrored repeat across, clamp down",
        texture: 7,
        rect: rect(40.0, 1140.0, 440.0, 440.0, -1.25, 2.25, -1.25, 2.25),
        mag: N,
        min: N,
        mip: None,
        wrap: [Wrap::MirroredRepeat, Wrap::ClampToEdge],
    },
    Test {
        name: "clamp across, repeat down",
        texture: 7,
        rect: rect(520.0, 1140.0, 440.0, 440.0, -1.25, 2.25, -1.25, 2.25),
        mag: N,
        min: N,
        mip: None,
        wrap: [Wrap::ClampToEdge, Wrap::Repeat],
    },
];

const fn mip(name: &'static str, x: f32, y: f32, size: f32, filter: Filter) -> Test {
    Test {
        name,
        texture: 8,
        rect: rect(x, y, size, size, 0.0, 1.0, 0.0, 1.0),
        mag: N,
        min: filter,
        mip: Some(filter),
        wrap: CLAMP,
    }
}

/// The mipmaps: one scene. The 128 × 128 texture's levels at 1, 1/2, ... 1/16 scale (the
/// nearest level), and trilinear at 45 and 90 pixels (between levels 1 and 2, and 0 and 1)
/// and at sizes from 124 to 66 pixels (the fraction between levels 0 and 1 from 0.05 to 0.96).
pub const MIP_TESTS: [Test; 15] = [
    mip("level 0: 128 pixels, nearest level", 40.0, 40.0, 128.0, N),
    mip("level 1: 64 pixels, nearest level", 200.0, 40.0, 64.0, N),
    mip("level 2: 32 pixels, nearest level", 300.0, 40.0, 32.0, N),
    mip("level 3: 16 pixels, nearest level", 360.0, 40.0, 16.0, N),
    mip("level 4: 8 pixels, nearest level", 400.0, 40.0, 8.0, N),
    mip("45 pixels, trilinear (levels 1 and 2)", 40.0, 200.0, 45.0, L),
    mip("90 pixels, trilinear (levels 0 and 1)", 120.0, 200.0, 90.0, L),
    mip("124 pixels, trilinear", 40.0, 360.0, 124.0, L),
    mip("120 pixels, trilinear", 180.0, 360.0, 120.0, L),
    mip("112 pixels, trilinear", 320.0, 360.0, 112.0, L),
    mip("104 pixels, trilinear", 460.0, 360.0, 104.0, L),
    mip("96 pixels, trilinear", 40.0, 500.0, 96.0, L),
    mip("80 pixels, trilinear", 180.0, 500.0, 80.0, L),
    mip("72 pixels, trilinear", 320.0, 500.0, 72.0, L),
    mip("66 pixels, trilinear", 460.0, 500.0, 66.0, L),
];

/// The textures, in GPU memory, and the programs.
pub struct Textures {
    pub buffers: [Buffer; TEXTURES.len()],
    pub vertex: VertexProgram,
    pub pixel: PixelShader,
}

/// The texture tests' varyings: the coordinates.
pub const VARYINGS: [u8; 1] = [2];

/// Puts [`TEXTURES`] in GPU memory.
pub fn build(memory: &mut Memory, vertex: VertexProgram, pixel: PixelShader) -> Result<Textures, sgx_mem::Error> {
    let mut buffers = [None; TEXTURES.len()];
    for (slot, spec) in buffers.iter_mut().zip(TEXTURES.iter()) {
        let buffer = memory.alloc(GENERAL_HEAP, spec.bytes().next_multiple_of(4), 0x1000, sgx_mem::PLAIN)?;
        fill(&buffer, spec);
        *slot = Some(buffer);
    }
    Ok(Textures { buffers: buffers.map(|b| b.expect("built")), vertex, pixel })
}

/// `test`'s texture as the TAG samples it.
fn texture(textures: &Textures, test: &Test) -> Texture {
    let spec = &TEXTURES[test.texture];
    Texture {
        va: textures.buffers[test.texture].va,
        width: spec.width,
        height: spec.height,
        format: spec.format,
        layout: match spec.stride {
            Some(stride) => TexelLayout::Strided { stride },
            None => TexelLayout::Twiddled,
        },
        mag: test.mag,
        min: test.min,
        mip: test.mip,
        wrap_s: test.wrap[0],
        wrap_t: test.wrap[1],
    }
}

const QUAD: [u16; 6] = [0, 1, 2, 0, 2, 3];

/// Calls `f` with `tests`' meshes.
pub fn with_meshes<R, const T: usize>(textures: &Textures, tests: &[Test; T], f: impl FnOnce(&[Mesh]) -> R) -> R {
    let vertices = tests.each_ref().map(|t| {
        let [x0, y0, x1, y1] = t.rect.pixels;
        let [u0, u1, v0, v1] = t.rect.uv;
        let vertex = |x: f32, y: f32, u: f32, v: f32| {
            let (x, y) = VIEWPORT.from_pixels(x, y);
            Vertex { x, y, z: 0.0, colour: 0, u, v }
        };
        [vertex(x0, y0, u0, v0), vertex(x1, y0, u1, v0), vertex(x1, y1, u1, v1), vertex(x0, y1, u0, v1)]
    });
    let states = tests.each_ref().map(|t| [texture(textures, t)]);
    let mesh = |k: usize| Mesh {
        vertices: &vertices[k],
        indices: &QUAD,
        shading: Shading::Gouraud,
        viewport: Some(VIEWPORT),
        depth: Depth::OFF,
        transform: None,
        colour: None,
        texture: None,
        modulate: false,
        own: None,
        vertex: Some(OwnVertex { program: textures.vertex, uniforms: &[] }),
        cull: Cull::None,
        layout: None,
        pixel: Some(OwnPixelProgram { shader: textures.pixel, textures: &states[k], uniforms: &[] }),
        buffers: None,
    };
    let meshes: [Mesh; T] = core::array::from_fn(mesh);
    f(&meshes)
}

/// Where coordinate `t` (in texels, `size` of them) falls under `wrap`: a texel index.
fn wrap_index(i: i32, size: u32, wrap: Wrap) -> u32 {
    let n = size as i32;
    match wrap {
        Wrap::Repeat => i.rem_euclid(n) as u32,
        Wrap::MirroredRepeat => {
            let m = i.rem_euclid(2 * n);
            (if m >= n { 2 * n - 1 - m } else { m }) as u32
        }
        Wrap::ClampToEdge => i.clamp(0, n - 1) as u32,
    }
}

/// The level-`level` texel at texel coordinates (`s`, `t`) (in that level's texels), nearest or
/// bilinear as the TAG filters (measured, exact): the weights in 64ths of a texel, truncated;
/// each line's two texels blended and rounded, then the two lines. `None` (not checked) where
/// a coordinate is within 2 % of a texel's edge (nearest) or of a weight's step (bilinear),
/// where the GPU's rounding of the coordinates may go either way.
fn filtered(spec: &Spec, test: &Test, level: u32, s: f32, t: f32, filter: Filter) -> Option<[u32; 4]> {
    let (w, h) = ((spec.width >> level).max(1), (spec.height >> level).max(1));
    let at = |i: i32, j: i32| {
        let (x, y) = (wrap_index(i, w, test.wrap[0]), wrap_index(j, h, test.wrap[1]));
        stored(spec.format, texel(spec, level, x, y)).map(u32::from)
    };
    let near_step = |v: f32| {
        let f = v - v.floor_();
        !(0.02..=0.98).contains(&f)
    };
    match filter {
        Filter::Nearest if near_step(s) || near_step(t) => None,
        Filter::Nearest => Some(at(s.floor_() as i32, t.floor_() as i32)),
        Filter::Linear => {
            let (s, t) = (s - 0.5, t - 0.5);
            let (i, j) = (s.floor_() as i32, t.floor_() as i32);
            let (a, b) = (64.0 * (s - s.floor_()), 64.0 * (t - t.floor_()));
            if near_step(a) || near_step(b) {
                return None;
            }
            let (a, b) = (a as u32, b as u32);
            let (c00, c10, c01, c11) = (at(i, j), at(i + 1, j), at(i, j + 1), at(i + 1, j + 1));
            Some(core::array::from_fn(|k| lerp(lerp(c00[k], c10[k], a), lerp(c01[k], c11[k], a), b)))
        }
    }
}

/// `x` to `y` by `w` 64ths, rounded: the TAG's blend.
fn lerp(x: u32, y: u32, w: u32) -> u32 {
    (x * (64 - w) + y * w + 32) >> 6
}

/// What `test`'s pixel (`x`, `y`) should sample: the least and the most of each channel (red,
/// green, blue, alpha; the same but between mip levels). `None` outside the rectangle, within
/// 1.5 pixels of its edge, or where [`filtered`] does not check.
///
/// The coordinates are those at the pixel's top left corner (where the iterators sample). The
/// level of detail is log2 of the texels a pixel, the larger way; between levels (trilinear)
/// the TAG blends by 64ths of its fraction, which it takes from the coordinates' differences
/// across the 2 × 2 pixels: the 64th below, give or take one (measured).
pub fn expected(test: &Test, x: u32, y: u32) -> Option<([u32; 4], [u32; 4])> {
    let [x0, y0, x1, y1] = test.rect.pixels;
    let (cx, cy) = (x as f32 + 0.5, y as f32 + 0.5);
    if cx < x0 + 1.5 || cx > x1 - 1.5 || cy < y0 + 1.5 || cy > y1 - 1.5 {
        return None;
    }
    let [u0, u1, v0, v1] = test.rect.uv;
    let u = u0 + (x as f32 - x0) * (u1 - u0) / (x1 - x0);
    let v = v0 + (y as f32 - y0) * (v1 - v0) / (y1 - y0);
    let spec = &TEXTURES[test.texture];
    let rho = ((u1 - u0) * spec.width as f32 / (x1 - x0)).max((v1 - v0) * spec.height as f32 / (y1 - y0));
    let lod = libm_log2(rho);
    let sample = |level: u32, filter: Filter| {
        let (w, h) = ((spec.width >> level).max(1) as f32, (spec.height >> level).max(1) as f32);
        filtered(spec, test, level, u * w, v * h, filter)
    };
    let one = |c: [u32; 4]| Some((c, c));
    match test.mip {
        None => one(sample(0, if lod <= 0.0 { test.mag } else { test.min })?),
        Some(Filter::Nearest) => one(sample((lod + 0.5).floor_().max(0.0) as u32, test.min)?),
        Some(Filter::Linear) => {
            let l = lod.max(0.0);
            let d = l.floor_() as u32;
            let w = (64.0 * (l - l.floor_())) as u32;
            let (a, b) = (sample(d, test.min)?, sample(d + 1, test.min)?);
            let (lo, hi) = (w.saturating_sub(1), (w + 1).min(64));
            let ends: [(u32, u32); 4] = core::array::from_fn(|k| {
                let (p, q) = (lerp(a[k], b[k], lo), lerp(a[k], b[k], hi));
                (p.min(q), p.max(q))
            });
            Some((ends.map(|e| e.0), ends.map(|e| e.1)))
        }
    }
}

/// `floor` for `f32` without `std`.
trait Floor {
    fn floor_(self) -> f32;
}

impl Floor for f32 {
    fn floor_(self) -> f32 {
        let t = self as i32 as f32;
        if t > self { t - 1.0 } else { t }
    }
}

/// log2 of a positive float, closely enough for a scale: the exponent, and the mantissa's by a
/// short series.
fn libm_log2(x: f32) -> f32 {
    let bits = x.to_bits();
    let exponent = ((bits >> 23) & 0xFF) as i32 - 127;
    let m = f32::from_bits((bits & 0x007F_FFFF) | 0x3F80_0000); // 1 ≤ m < 2
    // ln(m) by atanh: 2(z + z³/3 + z⁵/5 + z⁷/7 + z⁹/9), z = (m − 1)/(m + 1) ≤ 1/3.
    let z = (m - 1.0) / (m + 1.0);
    let z2 = z * z;
    let ln = 2.0 * z * (1.0 + z2 * (1.0 / 3.0 + z2 * (1.0 / 5.0 + z2 * (1.0 / 7.0 + z2 / 9.0))));
    exponent as f32 + ln * core::f32::consts::LOG2_E
}
