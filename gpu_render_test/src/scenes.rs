//! The triangle scenes `gpu_render_test` draws over the copied source, and the check of each:
//! a reference rasteriser that says, pixel by pixel, which triangle should show and in what
//! colour, with the depth test resolved in drawing order as the ISP does.
//!
//! Every triangle is given in pixels (and depth in normalised device coordinates); with
//! [`VIEWPORT`] it is handed to the GPU as normalised device coordinates that land on those
//! pixels. Pixels within 2 of any triangle's edge are not checked, nor those where two depths
//! are too close to call.

use exynos_5410_rs::drivers::sgx_render::{Affine, ColourAffine, Compare, Depth, Shading, Surface, Triangle, Vertex, Viewport};

/// The source pattern (`width` × `height`): red across, green down, blue squares of 64 pixels.
pub fn pattern(x: u32, y: u32, width: u32, height: u32) -> u32 {
    let r = x * 255 / width;
    let g = y * 255 / height;
    let b = if (x ^ y) & 0x40 != 0 { 0xFF } else { 0x20 };
    r << 16 | g << 8 | b
}

/// The viewport the scenes that use one go through: not the whole screen, so that the
/// transform shows.
pub const VIEWPORT: Viewport = Viewport { x: 100.0, y: 300.0, width: 880.0, height: 1200.0, near: 0.0, far: 1.0 };

/// A triangle as the check sees it: corners in pixels with a depth in normalised device
/// coordinates (−1 near, 1 far) and a colour (byte 0 red).
#[derive(Clone, Copy)]
pub struct Spec {
    pub corners: [(f32, f32, f32, u32); 3],
    pub shading: Shading,
    pub depth: Depth,
}

/// A scene: its name, whether it goes through [`VIEWPORT`], its triangles in drawing order,
/// and a transform our own vertex program applies to them (in normalised device
/// coordinates, so only with the viewport).
pub struct Test {
    pub name: &'static str,
    pub viewport: bool,
    pub triangles: &'static [Spec],
    pub transform: Option<Affine>,
    /// A transform of the colour our own pixel program applies.
    pub colour: Option<ColourAffine>,
    /// Whether the triangles sample the source (our own pixel program, `smp2d`), at the
    /// coordinates their corner colours carry (red u, green v, in 1/255).
    pub texture: bool,
}

/// Every channel as it is.
const IDENTITY: ColourAffine = ColourAffine { scale: [1.0; 4], bias: [0.0; 4] };
/// Red halved and lifted, green as it is, blue quartered and lifted by a half.
const GRADE: ColourAffine = ColourAffine { scale: [0.5, 1.0, 0.25, 1.0], bias: [0.25, 0.0, 0.5, 0.0] };
/// The negative: 1 − each channel.
const INVERT: ColourAffine = ColourAffine { scale: [-1.0, -1.0, -1.0, 1.0], bias: [1.0, 1.0, 1.0, 0.0] };

/// 30 degrees counterclockwise, scaled by 0.7, about the viewport's centre.
const TURN: Affine = Affine::rotate_scale(0.5, 0.866_025_4, 0.7, 0.0, 0.0);
/// 20 degrees clockwise, scaled by 0.9, about a point off centre.
const TILT: Affine = Affine::rotate_scale(-0.342_020_1, 0.939_692_6, 0.9, 0.2, -0.1);

const RED: u32 = 0xFF00_00FF;
const GREEN: u32 = 0xFF00_FF00;
const BLUE: u32 = 0xFFFF_0000;

/// The red, green and blue triangle of the first scenes.
const RGB: [(f32, f32, f32, u32); 3] = [(540.0, 400.0, 0.0, RED), (950.0, 1450.0, 0.0, GREEN), (130.0, 1450.0, 0.0, BLUE)];

/// Two triangles that overlap: a red one, near (depth −0.5), and a blue one, far (0.5).
const NEAR: [(f32, f32, f32, u32); 3] = [(200.0, 450.0, -0.5, RED), (800.0, 520.0, -0.5, RED), (300.0, 1300.0, -0.5, RED)];
const FAR: [(f32, f32, f32, u32); 3] = [(880.0, 420.0, 0.5, BLUE), (900.0, 1400.0, 0.5, BLUE), (150.0, 950.0, 0.5, BLUE)];
/// The blue one tilted through the red one's depth: from −0.8 at its top to 0.8 at its bottom,
/// so that the two intersect along a line.
const TILTED: [(f32, f32, f32, u32); 3] = [(880.0, 420.0, -0.8, BLUE), (900.0, 1400.0, 0.8, BLUE), (150.0, 950.0, 0.0, BLUE)];

/// The red, green and blue triangle's corners with texture coordinates that mirror the source
/// left to right: u = 1 − x / 1080, v = y / 1920, in 1/255.
const MIRRORED: [(f32, f32, f32, u32); 3] = [(540.0, 400.0, 0.0, 128 | 53 << 8), (950.0, 1450.0, 0.0, 31 | 193 << 8), (130.0, 1450.0, 0.0, 224 | 193 << 8)];

pub const TESTS: [Test; 13] = [
    Test {
        name: "flat, pixels",
        viewport: false,
        triangles: &[Spec { corners: RGB, shading: Shading::Flat, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: false,
    },
    Test {
        name: "Gouraud, pixels",
        viewport: false,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: false,
    },
    Test {
        name: "Gouraud, viewport",
        viewport: true,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: false,
    },
    Test {
        name: "near then far, no depth test (the far one on top)",
        viewport: true,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::OFF },
            Spec { corners: FAR, shading: Shading::Flat, depth: Depth::OFF },
        ],
        transform: None,
        colour: None,
        texture: false,
    },
    Test {
        name: "near then far, depth less (the near one on top)",
        viewport: true,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: FAR, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: None,
        colour: None,
        texture: false,
    },
    Test {
        name: "intersecting, depth less",
        viewport: true,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: TILTED, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: None,
        colour: None,
        texture: false,
    },
    Test {
        name: "our vertex program: Gouraud, turned 30 degrees and scaled 0.7",
        viewport: true,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: Some(TURN),
        colour: None,
        texture: false,
    },
    Test {
        name: "our vertex program: intersecting, depth less, turned -20 degrees and scaled 0.9",
        viewport: true,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: TILTED, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: Some(TILT),
        colour: None,
        texture: false,
    },
    Test {
        name: "our pixel program: Gouraud through floats, unchanged",
        viewport: true,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: Some(IDENTITY),
        texture: false,
    },
    Test {
        name: "our pixel and vertex programs: Gouraud graded, turned 30 degrees",
        viewport: true,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: Some(TURN),
        colour: Some(GRADE),
        texture: false,
    },
    Test {
        name: "our pixel program: intersecting, depth less, inverted",
        viewport: true,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: TILTED, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: None,
        colour: Some(INVERT),
        texture: false,
    },
    Test {
        name: "our texture sample: the source mirrored",
        viewport: true,
        triangles: &[Spec { corners: MIRRORED, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: true,
    },
    Test {
        name: "our texture sample and vertex program: the source mirrored, turned 30 degrees",
        viewport: true,
        triangles: &[Spec { corners: MIRRORED, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: Some(TURN),
        colour: None,
        texture: true,
    },
];

/// The GPU's triangles for `test`: positions in pixels (depth as a window depth, 0.5 + z / 2,
/// which the clear's MTE state takes as it is), or normalised device coordinates through
/// [`VIEWPORT`]; `source` the surface a textured test samples.
pub fn triangles(test: &Test, source: &Surface) -> ([Triangle; 2], usize) {
    let none = Triangle {
        vertices: [Vertex { x: 0.0, y: 0.0, z: 0.0, colour: 0 }; 3],
        shading: Shading::Flat,
        viewport: None,
        depth: Depth::OFF,
        transform: None,
        colour: None,
        texture: None,
    };
    let mut out = [none; 2];
    for (slot, spec) in out.iter_mut().zip(test.triangles) {
        let vertices = spec.corners.map(|(x, y, z, colour)| {
            if test.viewport {
                let (x, y) = VIEWPORT.from_pixels(x, y);
                Vertex { x, y, z, colour }
            } else {
                Vertex { x, y, z: window_depth(z), colour }
            }
        });
        *slot = Triangle {
            vertices,
            shading: spec.shading,
            viewport: test.viewport.then_some(VIEWPORT),
            depth: spec.depth,
            transform: test.transform,
            colour: test.colour,
            texture: test.texture.then_some(*source),
        };
    }
    (out, test.triangles.len())
}

/// `test`'s triangles where they should land on screen: with the transform applied to the
/// corners (through normalised device coordinates).
pub fn placed(test: &Test) -> ([Spec; 2], usize) {
    let mut out = [test.triangles[0]; 2];
    for (slot, spec) in out.iter_mut().zip(test.triangles) {
        *slot = *spec;
        if let Some(t) = &test.transform {
            for c in slot.corners.iter_mut() {
                let (x, y) = VIEWPORT.from_pixels(c.0, c.1);
                let (x, y) = t.apply(x, y);
                (c.0, c.1) = VIEWPORT.to_pixels(x, y);
            }
        }
    }
    (out, test.triangles.len())
}

/// The depth a normalised device z gives with [`VIEWPORT`]'s range.
fn window_depth(z: f32) -> f32 {
    VIEWPORT.near + (1.0 + z) * (VIEWPORT.far - VIEWPORT.near) * 0.5
}

/// A square root without `std`: the VFP's.
fn sqrt(v: f32) -> f32 {
    let r: f32;
    // SAFETY: an arithmetic instruction, no memory or flags touched.
    unsafe { core::arch::asm!("vsqrt.f32 {0}, {1}", out(sreg) r, in(sreg) v, options(pure, nomem, nostack, preserves_flags)) };
    r
}

/// How far (`x`, `y`) lies inside the triangle, in pixels: the smallest distance to its edges,
/// negative outside.
fn inside(c: &[(f32, f32, f32, u32); 3], x: f32, y: f32) -> f32 {
    let area = (c[1].0 - c[0].0) * (c[2].1 - c[0].1) - (c[2].0 - c[0].0) * (c[1].1 - c[0].1);
    let mut least = f32::MAX;
    for i in 0..3 {
        let (a, b) = (&c[i], &c[(i + 1) % 3]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let mut d = (dx * (y - a.1) - dy * (x - a.0)) / sqrt(dx * dx + dy * dy);
        if area < 0.0 {
            d = -d;
        }
        least = least.min(d);
    }
    least
}

/// The barycentric weights of (`x`, `y`) in the triangle.
fn weights(c: &[(f32, f32, f32, u32); 3], x: f32, y: f32) -> [f32; 3] {
    let area = (c[1].0 - c[0].0) * (c[2].1 - c[0].1) - (c[2].0 - c[0].0) * (c[1].1 - c[0].1);
    let w1 = ((x - c[0].0) * (c[2].1 - c[0].1) - (c[2].0 - c[0].0) * (y - c[0].1)) / area;
    let w2 = ((c[1].0 - c[0].0) * (y - c[0].1) - (x - c[0].0) * (c[1].1 - c[0].1)) / area;
    [1.0 - w1 - w2, w1, w2]
}

/// The colour of `spec` at (`x`, `y`), 0xRRGGBB as the framebuffer holds it: the first
/// corner's when flat, the corners blended by weight with Gouraud; then `grade` applied in
/// 0.0..1.0 and clamped. With `texture` (the source's size), the source's pattern where the
/// blended red and green point, or `None` within 1.5 texels of a blue square's edge (where
/// the filter decides).
fn colour(spec: &Spec, grade: Option<&ColourAffine>, texture: Option<(u32, u32)>, x: f32, y: f32) -> Option<u32> {
    let w = match spec.shading {
        Shading::Flat => [1.0, 0.0, 0.0],
        Shading::Gouraud => weights(&spec.corners, x, y),
    };
    let mut out = [0.0f32; 3];
    for (corner, w) in spec.corners.iter().zip(w) {
        for (i, o) in out.iter_mut().enumerate() {
            *o += w * ((corner.3 >> (8 * i)) & 0xFF) as f32;
        }
    }
    if let Some((width, height)) = texture {
        let (u, v) = (out[0] / 255.0 * width as f32, out[1] / 255.0 * height as f32);
        let edge = |t: f32| {
            let m = t % 64.0;
            m < 1.5 || m > 62.5
        };
        if edge(u) || edge(v) {
            return None;
        }
        let (u, v) = ((u as u32).min(width - 1), (v as u32).min(height - 1));
        return Some(pattern(u, v, width, height));
    }
    if let Some(g) = grade {
        for (i, o) in out.iter_mut().enumerate() {
            *o = (g.scale[i] * (*o / 255.0) + g.bias[i]).clamp(0.0, 1.0) * 255.0;
        }
    }
    let [r, g, b] = out.map(|v| (v + 0.5).clamp(0.0, 255.0) as u32);
    Some(r << 16 | g << 8 | b)
}

fn passes(compare: Compare, depth: f32, there: f32) -> bool {
    match compare {
        Compare::Never => false,
        Compare::Less => depth < there,
        Compare::Equal => depth == there,
        Compare::LessEqual => depth <= there,
        Compare::Greater => depth > there,
        Compare::NotEqual => depth != there,
        Compare::GreaterEqual => depth >= there,
        Compare::Always => true,
    }
}

/// What pixel (`x`, `y`) should be after drawing `specs` (as [`placed`] gives them):
/// `Some(Some(colour))` a triangle's, `Some(None)` the source's, `None` not checked (near an
/// edge, or two depths within 0.002), with `grade` the test's colour transform and `texture`
/// the source's size if the triangles sample it.
pub fn expected(specs: &[Spec], grade: Option<&ColourAffine>, texture: Option<(u32, u32)>, x: f32, y: f32) -> Option<Option<u32>> {
    let mut depth = 1.0; // ISPBgObjDepth: what the background object leaves
    let mut shown = None;
    for spec in specs {
        let d = inside(&spec.corners, x, y);
        if d.abs() <= 2.0 {
            return None;
        }
        if d < 0.0 {
            continue;
        }
        let w = weights(&spec.corners, x, y);
        let z = window_depth(w[0] * spec.corners[0].2 + w[1] * spec.corners[1].2 + w[2] * spec.corners[2].2);
        if spec.depth.compare != Compare::Always && (z - depth).abs() < 0.002 {
            return None;
        }
        if passes(spec.depth.compare, z, depth) {
            shown = Some(colour(spec, grade, texture, x, y)?);
            if spec.depth.write {
                depth = z;
            }
        }
    }
    Some(shown)
}
