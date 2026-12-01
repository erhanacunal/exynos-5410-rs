//! The perspective cube (G3, `docs/PLAN.md`): a cube of 8 coloured corners and 12 triangles,
//! turned and seen through a perspective projection by a vertex program of our own
//! (`compiled.rs`'s `cube_vertex`: a 4 × 4 matrix in the uniforms, the position to clip space
//! with w ≠ 1), so that the MTE's divide by w, and the iterators' interpolation across a
//! triangle whose corners have different w, show. Drawn three ways: with the depth test and
//! no culling, and without the depth test under each of the two cull modes (each checked as
//! keeping the front faces and as keeping the back faces: measured, `Cull::Clockwise` keeps the
//! front ones).
//!
//! The check is a reference rasteriser of its own: each corner through the same matrix (the
//! same order of operations as the GPU's `vmad`s), divided by w, through [`VIEWPORT`]; the
//! depth interpolated linearly on screen, the colour perspective correct (each corner's
//! weight over its w), or linearly on screen to show that the check tells the two apart.

use exynos_5410_rs::drivers::sgx_render::{
    Compare, Cull, Depth, Mesh, OwnVertex, Shading, Vertex, VertexProgram, Viewport,
};

use crate::scenes::{self, sin_cos};

/// The whole screen.
pub const VIEWPORT: Viewport = Viewport { x: 0.0, y: 0.0, width: 1080.0, height: 1920.0, near: 0.0, far: 1.0 };

/// A 4 × 4 matrix, column by column (as the vertex program's uniforms: column *j* in
/// sa4*j*..sa4*j*+3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix(pub [f32; 16]);

impl Matrix {
    const fn columns(c: [[f32; 4]; 4]) -> Matrix {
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

    /// GL's `glFrustum` for a vertical field of view whose half angle has cotangent `f`,
    /// `aspect` the width over the height, depths `near` to `far` (to −1 and 1).
    pub fn perspective(f: f32, aspect: f32, near: f32, far: f32) -> Matrix {
        let d = near - far;
        Matrix::columns([
            [f / aspect, 0.0, 0.0, 0.0],
            [0.0, f, 0.0, 0.0],
            [0.0, 0.0, (near + far) / d, -1.0],
            [0.0, 0.0, 2.0 * near * far / d, 0.0],
        ])
    }

    pub fn translate(x: f32, y: f32, z: f32) -> Matrix {
        Matrix::columns([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [x, y, z, 1.0]])
    }

    pub fn scale(s: f32) -> Matrix {
        Matrix::columns([[s, 0.0, 0.0, 0.0], [0.0, s, 0.0, 0.0], [0.0, 0.0, s, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// A turn by `angle` radians about y (z towards x).
    pub fn rotate_y(angle: f32) -> Matrix {
        let (s, c) = sin_cos(angle);
        Matrix::columns([[c, 0.0, -s, 0.0], [0.0, 1.0, 0.0, 0.0], [s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// A turn by `angle` radians about x (y towards z).
    pub fn rotate_x(angle: f32) -> Matrix {
        let (s, c) = sin_cos(angle);
        Matrix::columns([[1.0, 0.0, 0.0, 0.0], [0.0, c, s, 0.0], [0.0, -s, c, 0.0], [0.0, 0.0, 0.0, 1.0]])
    }

    /// Where it takes (`x`, `y`, `z`, 1), in the vertex program's order: column 3 + column 0 ×
    /// x, + column 1 × y, + column 2 × z, each step rounded (`vmad` rounds the product, then
    /// the sum).
    pub fn apply(&self, x: f32, y: f32, z: f32) -> [f32; 4] {
        let m = &self.0;
        core::array::from_fn(|i| ((m[12 + i] + m[i] * x) + m[4 + i] * y) + m[8 + i] * z)
    }

    /// Its words, the vertex program's uniforms.
    pub fn uniforms(&self) -> [u32; 16] {
        self.0.map(f32::to_bits)
    }
}

/// The matrix the cube is drawn with: scaled by 0.8, turned 0.45 radians about x and 0.6
/// about y, 5 units in front of the eye, through a projection with a 90 degree vertical field
/// of view over the screen, depths 1 to 10. The corners' w go from about 3.6 to 6.4.
pub fn matrix() -> Matrix {
    let model = Matrix::translate(0.0, 0.0, -5.0)
        .mul(&Matrix::rotate_y(0.6))
        .mul(&Matrix::rotate_x(0.45))
        .mul(&Matrix::scale(0.8));
    Matrix::perspective(1.0, VIEWPORT.width / VIEWPORT.height, 1.0, 10.0).mul(&model)
}

/// Corner `i` of the cube: x −1 or 1 by bit 0, y by bit 1, z by bit 2; red by bit 0, green by
/// bit 1, blue by bit 2 (byte 0 red), so that colours change by 255 along every edge.
fn corner(i: usize) -> ([f32; 3], u32) {
    let s = |bit: usize| if i >> bit & 1 == 1 { 1.0 } else { -1.0 };
    let c = |bit: usize| if i >> bit & 1 == 1 { 0xFFu32 } else { 0 };
    ([s(0), s(1), s(2)], 0xFF00_0000 | c(2) << 16 | c(1) << 8 | c(0))
}

/// The faces, each four corners counterclockwise seen from outside (with y up); two
/// triangles each, (a, b, c) and (a, c, d).
const FACES: [[u16; 4]; 6] = [[4, 5, 7, 6], [1, 0, 2, 3], [5, 1, 3, 7], [0, 4, 6, 2], [6, 7, 3, 2], [0, 1, 5, 4]];

/// The cube's indices: 12 triangles.
fn indices() -> [u16; 36] {
    let mut out = [0; 36];
    for (f, [a, b, c, d]) in FACES.iter().enumerate() {
        out[6 * f..6 * f + 6].copy_from_slice(&[*a, *b, *c, *a, *c, *d]);
    }
    out
}

/// A drawing of the cube.
pub struct Test {
    pub name: &'static str,
    pub depth: Depth,
    pub cull: Cull,
}

pub const TESTS: [Test; 3] = [
    Test { name: "the cube in perspective, depth test, no culling", depth: Depth::LESS, cull: Cull::None },
    Test { name: "the cube, the clockwise culled, no depth test", depth: Depth::OFF, cull: Cull::Clockwise },
    Test {
        name: "the cube, the counterclockwise culled, no depth test",
        depth: Depth::OFF,
        cull: Cull::Counterclockwise,
    },
];

/// Calls `f` with `test`'s mesh: the cube's 8 vertices and 36 indices, drawn by `program`
/// with [`matrix`] as its uniforms.
pub fn with_mesh<R>(test: &Test, program: VertexProgram, f: impl FnOnce(&[Mesh]) -> R) -> R {
    let vertices: [Vertex; 8] = core::array::from_fn(|i| {
        let ([x, y, z], colour) = corner(i);
        Vertex { x, y, z, colour, u: 0.0, v: 0.0 }
    });
    let indices = indices();
    let uniforms = matrix().uniforms();
    let mesh = Mesh {
        vertices: &vertices,
        indices: &indices,
        shading: Shading::Gouraud,
        viewport: Some(VIEWPORT),
        depth: test.depth,
        transform: None,
        colour: None,
        texture: None,
        modulate: false,
        own: None,
        vertex: Some(OwnVertex { program, uniforms: &uniforms }),
        cull: test.cull,
    };
    f(&[mesh])
}

/// A triangle where it lands: each corner's x, y in pixels, window depth and colour, and
/// 1 / w.
#[derive(Clone, Copy)]
pub struct Placed {
    pub corners: [(f32, f32, f32, u32); 3],
    pub rw: [f32; 3],
}

/// The cube's 12 triangles as [`matrix`] places them, in drawing order.
pub fn placed() -> [Placed; 12] {
    let m = matrix();
    let indices = indices();
    core::array::from_fn(|t| {
        let mut p = Placed { corners: [(0.0, 0.0, 0.0, 0); 3], rw: [0.0; 3] };
        for k in 0..3 {
            let ([x, y, z], colour) = corner(indices[3 * t + k] as usize);
            let [cx, cy, cz, cw] = m.apply(x, y, z);
            let (sx, sy) = VIEWPORT.to_pixels(cx / cw, cy / cw);
            let depth = VIEWPORT.near + (1.0 + cz / cw) * (VIEWPORT.far - VIEWPORT.near) * 0.5;
            p.corners[k] = (sx, sy, depth, colour);
            p.rw[k] = 1.0 / cw;
        }
        p
    })
}

/// Which triangles a model of the render keeps, by their winding as seen on the screen: a
/// guess at what a cull mode drops, the check tells which.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Keep {
    All,
    /// Counterclockwise on the screen: the cube's front faces.
    Counterclockwise,
    /// Clockwise: its back faces.
    Clockwise,
}

/// A model of the render: which triangles, and the colour perspective correct or linear.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    pub name: &'static str,
    pub keep: Keep,
    pub perspective: bool,
}

/// The models each of [`TESTS`] is checked against, the one it should match first (the
/// check prints the first's wrong pixels).
pub fn models(test: &Test) -> [Model; 2] {
    let model = |name, keep, perspective| Model { name, keep, perspective };
    let (front, back) = (
        model("keeps the counterclockwise (the front faces)", Keep::Counterclockwise, true),
        model("keeps the clockwise (the back faces)", Keep::Clockwise, true),
    );
    match test.cull {
        Cull::None => [model("perspective correct", Keep::All, true), model("linear on screen", Keep::All, false)],
        Cull::Clockwise => [front, back],
        Cull::Counterclockwise => [back, front],
    }
}

fn area(c: &[(f32, f32, f32, u32); 3]) -> f32 {
    (c[1].0 - c[0].0) * (c[2].1 - c[0].1) - (c[2].0 - c[0].0) * (c[1].1 - c[0].1)
}

/// What pixel (`x`, `y`) (its centre) should be after `placed` drawn with `depth` under
/// `model`: `Some(Some(colour))` a triangle's (0xRRGGBB), `Some(None)` the source's, `None`
/// not checked (within 2 pixels of an edge, or two depths within 0.002).
pub fn expected(placed: &[Placed], depth: Depth, model: Model, x: f32, y: f32) -> Option<Option<u32>> {
    let mut there = 1.0;
    let mut shown = None;
    for p in placed {
        // With y down, a negative area is counterclockwise as seen.
        let a = area(&p.corners);
        let kept = match model.keep {
            Keep::All => true,
            Keep::Counterclockwise => a < 0.0,
            Keep::Clockwise => a > 0.0,
        };
        if !kept {
            continue;
        }
        let d = scenes::inside(&p.corners, x, y);
        if d.abs() <= 2.0 {
            return None;
        }
        if d < 0.0 {
            continue;
        }
        let w = scenes::weights(&p.corners, x, y);
        let z = w[0] * p.corners[0].2 + w[1] * p.corners[1].2 + w[2] * p.corners[2].2;
        if depth.compare != Compare::Always && (z - there).abs() < 0.002 {
            return None;
        }
        if scenes::passes(depth.compare, z, there) {
            // The colour at the pixel's top left corner, as the iterators give it.
            let mut w = scenes::weights(&p.corners, x - 0.5, y - 0.5);
            if model.perspective {
                let s: f32 = (0..3).map(|k| w[k] * p.rw[k]).sum();
                w = core::array::from_fn(|k| w[k] * p.rw[k] / s);
            }
            let mut out = [0.0f32; 3];
            for (corner, w) in p.corners.iter().zip(w) {
                for (i, o) in out.iter_mut().enumerate() {
                    *o += w * ((corner.3 >> (8 * i)) & 0xFF) as f32;
                }
            }
            let [r, g, b] = out.map(|v| (v + 0.5).clamp(0.0, 255.0) as u32);
            shown = Some(r << 16 | g << 8 | b);
            if depth.write {
                there = z;
            }
        }
    }
    Some(shown)
}
