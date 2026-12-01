//! Blending (G3, `docs/PLAN.md`): see-through layers over a 3D scene, as a UI draws them. The
//! perspective cube (`cube.rs`'s first test: depth tested, opaque), then [`LAYERS`]: screen
//! rectangles without the depth test, each blended into what is there by a pixel program of
//! its own ([`PixelShader::blended`]: its colour, a varying, then the blend's `sop2`), in the
//! order drawn. They overlap the cube, the source and one another, so that each blends into
//! the cube's colours, the source's and the layers' before it.
//!
//! The check: GL's blending (`glBlendFuncSeparate`, `glBlendEquation`) in floats, layer after
//! layer, over the cube's model (or the source where the cube is not), into bytes; and a model
//! with the layers drawn opaque, which the check must tell apart.

use exynos_5410_rs::drivers::sgx_mem::Memory;
use exynos_5410_rs::drivers::sgx_render::{
    Blend, Cull, Depth, Equation, Error, Factor, Mesh, OwnPixelProgram, OwnVertex, PixelShader, Shading, Surface,
    Vertex,
};

use crate::cube::{self, Matrix, VIEWPORT};

/// A blended rectangle: its corners in pixels (left, top, right, bottom), its colour (red,
/// green, blue, alpha; the alpha at the left edge, going linearly to `alpha_right` at the
/// right one), how it blends.
pub struct Layer {
    pub name: &'static str,
    pub rect: [f32; 4],
    pub colour: [u8; 4],
    pub alpha_right: u8,
    pub blend: Blend,
}

/// Its colour flat: the same alpha at both edges.
const fn flat(name: &'static str, rect: [f32; 4], colour: [u8; 4], blend: Blend) -> Layer {
    Layer { name, rect, colour, alpha_right: colour[3], blend }
}

const ADD: Blend = Blend::func(Factor::One, Factor::One);

/// The layers, in drawing order. The cube is about x 200 to 880, y 630 to 1290.
pub const LAYERS: [Layer; 11] = [
    flat("a black scrim, alpha 96, over", [40.0, 40.0, 1040.0, 1880.0], [0, 0, 0, 96], Blend::OVER),
    Layer {
        name: "alpha 0 to 255 left to right, over",
        rect: [80.0, 120.0, 1000.0, 420.0],
        colour: [255, 200, 40, 0],
        alpha_right: 255,
        blend: Blend::OVER,
    },
    flat(
        "screen (1 - destination colour, 1)",
        [300.0, 260.0, 780.0, 560.0],
        [120, 60, 200, 255],
        Blend::func(Factor::OneMinusDstColour, Factor::One),
    ),
    flat("added (1, 1)", [80.0, 560.0, 520.0, 940.0], [40, 90, 160, 255], ADD),
    flat(
        "multiplied (destination colour, 0)",
        [560.0, 560.0, 1000.0, 940.0],
        [255, 128, 64, 255],
        Blend::func(Factor::DstColour, Factor::Zero),
    ),
    flat(
        "subtracted, source - destination",
        [80.0, 1000.0, 520.0, 1380.0],
        [200, 200, 200, 255],
        ADD.equation(Equation::Subtract),
    ),
    flat(
        "reverse subtracted, destination - source",
        [560.0, 1000.0, 1000.0, 1380.0],
        [40, 80, 120, 255],
        ADD.equation(Equation::ReverseSubtract),
    ),
    flat("min", [80.0, 1460.0, 520.0, 1840.0], [128, 255, 30, 255], ADD.equation(Equation::Min)),
    flat("max", [560.0, 1460.0, 1000.0, 1840.0], [100, 20, 200, 255], ADD.equation(Equation::Max)),
    flat("red, alpha 192, over the cube", [300.0, 760.0, 780.0, 1220.0], [255, 0, 0, 192], Blend::OVER),
    flat(
        "source colour, 1 - source colour (alpha 1, 0)",
        [420.0, 1300.0, 660.0, 1560.0],
        [64, 128, 192, 10],
        Blend {
            colour: Equation::Add,
            alpha: Equation::Add,
            src_colour: Factor::SrcColour,
            dst_colour: Factor::OneMinusSrcColour,
            src_alpha: Factor::One,
            dst_alpha: Factor::Zero,
        },
    ),
];

/// The layers' pixel program's varyings: the colour, 4 floats.
pub const VARYINGS: [u8; 1] = [4];

/// The cube's programs, and each layer's pixel program (the same code, blended its way).
pub struct Programs {
    pub cube: cube::Programs,
    pub layers: [PixelShader; LAYERS.len()],
}

/// The layers' vertex program's uniforms: the identity, so that positions go to clip space as
/// they are (w = 1).
const IDENTITY: Matrix = Matrix([1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);

/// A rectangle's two triangles.
const QUAD: [u16; 6] = [0, 1, 2, 0, 2, 3];

/// A layer's corners, normalised device coordinates, the colour packed (byte 0 red).
fn corners(layer: &Layer) -> [Vertex; 4] {
    let [x0, y0, x1, y1] = layer.rect;
    let [r, g, b, a] = layer.colour.map(u32::from);
    let colour = |alpha: u32| r | g << 8 | b << 16 | alpha << 24;
    let vertex = |x: f32, y: f32, alpha: u32| {
        let (x, y) = VIEWPORT.from_pixels(x, y);
        Vertex { x, y, z: 0.0, colour: colour(alpha), u: 0.0, v: 0.0 }
    };
    let right = u32::from(layer.alpha_right);
    [vertex(x0, y0, a), vertex(x1, y0, right), vertex(x1, y1, right), vertex(x0, y1, a)]
}

/// Calls `f` with the scene's meshes: the cube, then the layers.
pub fn with_meshes<R>(programs: &Programs, source: &Surface, f: impl FnOnce(&[Mesh]) -> R) -> R {
    let vertices = LAYERS.each_ref().map(corners);
    let uniforms = IDENTITY.uniforms();
    cube::with_mesh(&cube::TESTS[0], &programs.cube, source, |cube| {
        let layer = |k: usize| Mesh {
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
            vertex: Some(OwnVertex { program: programs.cube.plain, uniforms: &uniforms }),
            cull: Cull::None,
            layout: None,
            pixel: Some(OwnPixelProgram { shader: programs.layers[k], textures: &[], uniforms: &[] }),
            buffers: None,
        };
        let mut meshes = [cube[0]; 1 + LAYERS.len()];
        for (k, mesh) in meshes[1..].iter_mut().enumerate() {
            *mesh = layer(k);
        }
        f(&meshes)
    })
}

/// Builds each layer's pixel program (`core`, the compiled `BLEND_PIXEL`) with its blend.
pub fn layer_shaders(memory: &mut Memory, core: &[u32], temps: u32) -> Result<[PixelShader; LAYERS.len()], Error> {
    let mut out = [None; LAYERS.len()];
    for (slot, layer) in out.iter_mut().zip(LAYERS.iter()) {
        *slot = Some(PixelShader::blended(memory, core, temps, &VARYINGS, Some(layer.blend))?);
    }
    Ok(out.map(|s| s.expect("built")))
}

/// A factor's value for colour channel `c` (3 for alpha), the source `s` and destination `d`
/// in 0.0..1.0 (the destination's alpha 1: the framebuffer has none, and GL then takes it as
/// 1).
fn factor(f: Factor, s: [f32; 4], d: [f32; 4], c: usize) -> f32 {
    match f {
        Factor::Zero => 0.0,
        Factor::One => 1.0,
        Factor::SrcColour => s[c],
        Factor::OneMinusSrcColour => 1.0 - s[c],
        Factor::SrcAlpha => s[3],
        Factor::OneMinusSrcAlpha => 1.0 - s[3],
        Factor::DstAlpha => 1.0,
        Factor::OneMinusDstAlpha => 0.0,
        Factor::DstColour => d[c],
        Factor::OneMinusDstColour => 1.0 - d[c],
        Factor::SrcAlphaSaturate if c == 3 => 1.0,
        Factor::SrcAlphaSaturate => s[3].min(1.0 - d[3]),
    }
}

/// GL's blending of the source `s` (red, green, blue, alpha, 0.0..1.0) into the destination
/// `d`, for the colour channels.
fn blend(b: &Blend, s: [f32; 4], d: [f32; 4]) -> [f32; 3] {
    core::array::from_fn(|c| {
        let (x, y) = (s[c] * factor(b.src_colour, s, d, c), d[c] * factor(b.dst_colour, s, d, c));
        let v = match b.colour {
            Equation::Add => x + y,
            Equation::Subtract => x - y,
            Equation::ReverseSubtract => y - x,
            Equation::Min => s[c].min(d[c]),
            Equation::Max => s[c].max(d[c]),
        };
        v.clamp(0.0, 1.0)
    })
}

/// A byte from 0.0..1.0, rounded to the nearest.
fn byte(v: f32) -> u32 {
    (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u32
}

/// Where pixel (`x`, `y`) is against `layer`: `Some(true)` inside, `Some(false)` outside,
/// `None` within 2 pixels of an edge (its centre).
fn inside(layer: &Layer, x: u32, y: u32) -> Option<bool> {
    let [x0, y0, x1, y1] = layer.rect;
    let (cx, cy) = (x as f32 + 0.5, y as f32 + 0.5);
    let distance = (cx - x0).min(x1 - cx).min(cy - y0).min(y1 - cy);
    if distance.abs() <= 2.0 { None } else { Some(distance > 0.0) }
}

/// The layer's colour at pixel (`x`, `y`) as the pixel program packs it: the alpha linear in
/// x, at the pixel's left edge (where the iterators sample), rounded to a byte.
fn source(layer: &Layer, x: u32) -> [f32; 4] {
    let [x0, _, x1, _] = layer.rect;
    let (a0, a1) = (layer.colour[3] as f32, layer.alpha_right as f32);
    let a = byte((a0 + (a1 - a0) * (x as f32 - x0) / (x1 - x0)) / 255.0);
    let [r, g, b, _] = layer.colour.map(|v| v as f32 / 255.0);
    [r, g, b, a as f32 / 255.0]
}

/// What pixel (`x`, `y`) should be (0xRRGGBB) with `base` under the layers (the cube's colour
/// or the source's there), and the last layer drawn over it (`LAYERS.len()` for none); the
/// layers blended (or `opaque`, drawn over it as they are). `None` near a layer's edge.
pub fn expected(base: u32, x: u32, y: u32, opaque: bool) -> Option<(u32, usize)> {
    let mut d = [(base >> 16) & 0xFF, (base >> 8) & 0xFF, base & 0xFF].map(|v| v as f32 / 255.0);
    let mut top = LAYERS.len();
    for (k, layer) in LAYERS.iter().enumerate() {
        if !inside(layer, x, y)? {
            continue;
        }
        let s = source(layer, x);
        let blended = if opaque { [s[0], s[1], s[2]] } else { blend(&layer.blend, s, [d[0], d[1], d[2], 1.0]) };
        // What the tile keeps: bytes.
        d = blended.map(|v| byte(v) as f32 / 255.0);
        top = k;
    }
    let [r, g, b] = d.map(byte);
    Some((r << 16 | g << 8 | b, top))
}
