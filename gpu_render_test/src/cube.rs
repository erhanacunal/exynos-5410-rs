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
    Compare, Cull, Depth, Element, Layout, Mesh, OwnPixelProgram, OwnVertex, PixelShader, Shading, Surface, Texture,
    Vertex, VertexProgram, Viewport,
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
    let model = Matrix::translate(0.0, 0.0, -5.0).mul(&rotation()).mul(&Matrix::scale(0.8));
    Matrix::perspective(1.0, VIEWPORT.width / VIEWPORT.height, 1.0, 10.0).mul(&model)
}

/// The cube's turn alone: what the lit cube's normals go through.
fn rotation() -> Matrix {
    Matrix::rotate_y(0.6).mul(&Matrix::rotate_x(0.45))
}

/// The lit cube's light: the direction towards it, (0.3, 0.5, 0.8) normalised, times 0.75,
/// the diffuse light's strength; and the ambient light, 0.25. A face lit head on is 1.0.
const LIGHT: [f32; 3] = [0.227_294_5, 0.378_824_2, 0.606_118_7];
const AMBIENT: f32 = 0.25;

/// Each face's normal, in [`FACES`]' order.
const NORMALS: [[f32; 3]; 6] =
    [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]];

/// The lit cube's vertex `v` (four a face, [`FACES`]' corners): its position, normal and
/// colour.
fn lit_vertex(v: usize) -> ([f32; 3], [f32; 3], u32) {
    let (position, colour) = corner(FACES[v / 4][v % 4] as usize);
    (position, NORMALS[v / 4], colour)
}

/// The words a lit vertex has in its layout ([`LIT_ELEMENTS`]): x, y, z, a word no element
/// takes (a NaN), the normal, the colour.
const LIT_STRIDE: u32 = 8;

/// The lit cube's layout: the normal and the colour (words 4..7) to pa0..pa3, the position
/// (words 0..2) to pa4..pa6: neither where it is in the vertex, nor in its order.
const LIT_ELEMENTS: [Element; 2] =
    [Element { offset: 4, size: 4, register: 0 }, Element { offset: 0, size: 3, register: 4 }];

/// The lit cube's vertices, in its layout.
fn lit_words() -> [u32; 24 * LIT_STRIDE as usize] {
    let mut words = [0; 24 * LIT_STRIDE as usize];
    for (v, slot) in words.chunks_mut(LIT_STRIDE as usize).enumerate() {
        let ([x, y, z], [nx, ny, nz], colour) = lit_vertex(v);
        let f = f32::to_bits;
        slot.copy_from_slice(&[f(x), f(y), f(z), 0x7FC0_0000, f(nx), f(ny), f(nz), colour]);
    }
    words
}

/// The lit cube's indices: two triangles a face, (a, b, c) and (a, c, d) of its four.
fn lit_indices() -> [u16; 36] {
    core::array::from_fn(|k| {
        let f = (k / 6) as u16;
        4 * f + [0, 1, 2, 0, 2, 3][k % 6]
    })
}

/// The lit vertex program's uniforms: the matrix in sa0..sa15, the rotation's columns in
/// sa16, sa20, sa24 (x, y, z, 0), the light in sa28..sa30 (and 0), the ambient light in sa32.
fn lit_uniforms() -> [u32; 33] {
    let mut u = [0; 33];
    u[..16].copy_from_slice(&matrix().uniforms());
    let r = rotation().0;
    for j in 0..3 {
        for i in 0..3 {
            u[16 + 4 * j + i] = r[4 * j + i].to_bits();
        }
    }
    for i in 0..3 {
        u[28 + i] = LIGHT[i].to_bits();
    }
    u[32] = AMBIENT.to_bits();
    u
}

/// A lit vertex's colour, 0.0 to 255.0 a channel: its colour times the ambient light plus the
/// diffuse light, the normal turned (as the vertex program does it, column by column).
fn lit_colour(normal: [f32; 3], colour: u32) -> [f32; 3] {
    let r = rotation().0;
    let n: [f32; 3] = core::array::from_fn(|i| r[i] * normal[0] + r[4 + i] * normal[1] + r[8 + i] * normal[2]);
    let d = (n[0] * LIGHT[0] + n[1] * LIGHT[1] + n[2] * LIGHT[2]).max(0.0) + AMBIENT;
    bytes(colour).map(|c| c / 255.0 * d * 255.0)
}

/// A packed colour's red, green and blue (byte 0 red), 0.0 to 255.0.
fn bytes(colour: u32) -> [f32; 3] {
    core::array::from_fn(|i| ((colour >> (8 * i)) & 0xFF) as f32)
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
    pub kind: Kind,
}

/// Which cube.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// 8 vertices, coloured corners.
    Plain,
    /// 24 vertices (4 a face) with a normal each, in a layout of our own ([`LIT_ELEMENTS`]),
    /// lit by the vertex program (`compiled.rs`'s `lit_vertex`).
    Lit,
    /// The same with texture coordinates ([`VARYING_ELEMENTS`]), and a pixel program of our
    /// own (`compiled.rs`'s `varying_pixel`) that takes three varyings of 3, 2 and 4 floats
    /// and samples the source.
    Textured,
    /// A floor (two triangles, y = −1 under the eye) from 5 behind the eye to 60 in front of
    /// it: through the near plane (corners with w < 0) and the far one.
    Floor,
    /// The plain cube 2.2 in front of the eye: its nearest corners (at 0.8) in front of the
    /// near plane (1), so cut open by it.
    Near,
    /// A triangle reaching thousands of pixels past the screen on every side (corners at w 3
    /// to 8): what the guard band does.
    Huge,
}

/// The most vertices and indices a kind of [`clip_geometry`] has.
const CLIP_VERTICES: usize = 8;
const CLIP_INDICES: usize = 36;

/// The clipping tests' vertices (position, colour), indices and matrix.
fn clip_geometry(kind: Kind) -> ([([f32; 3], u32); CLIP_VERTICES], usize, [u16; CLIP_INDICES], usize, Matrix) {
    let projection = Matrix::perspective(1.0, VIEWPORT.width / VIEWPORT.height, 1.0, 10.0);
    let mut vertices = [([0.0; 3], 0); CLIP_VERTICES];
    let mut indices = [0; CLIP_INDICES];
    let (red, green, blue, white) = (0xFF00_00FF, 0xFF00_FF00, 0xFFFF_0000, 0xFFFF_FFFF);
    match kind {
        Kind::Floor => {
            vertices[..4].copy_from_slice(&[
                ([-30.0, -1.0, 5.0], red),
                ([30.0, -1.0, 5.0], green),
                ([30.0, -1.0, -60.0], blue),
                ([-30.0, -1.0, -60.0], white),
            ]);
            indices[..6].copy_from_slice(&[0, 1, 2, 0, 2, 3]);
            (vertices, 4, indices, 6, projection)
        }
        Kind::Near => {
            for (i, v) in vertices.iter_mut().enumerate() {
                *v = corner(i);
            }
            indices.copy_from_slice(&self::indices());
            let model = Matrix::translate(0.0, 0.0, -2.2).mul(&rotation()).mul(&Matrix::scale(0.8));
            (vertices, 8, indices, 36, projection.mul(&model))
        }
        _ => {
            vertices[..3].copy_from_slice(&[
                ([-30.0, -20.0, -3.0], red),
                ([40.0, -25.0, -8.0], green),
                ([-5.0, 50.0, -6.0], blue),
            ]);
            indices[..3].copy_from_slice(&[0, 1, 2]);
            (vertices, 3, indices, 3, projection)
        }
    }
}

/// The vertex and pixel programs the cubes are drawn with.
#[derive(Clone, Copy)]
pub struct Programs {
    pub plain: VertexProgram,
    pub lit: VertexProgram,
    pub varying: VertexProgram,
    pub pixel: PixelShader,
}

/// The textured cube's pixel program's varyings: the lit colour, the texture coordinates, the
/// normal's colour and 1.0.
pub const VARYINGS: [u8; 3] = [3, 2, 4];

/// The textured cube's pixel uniforms: the normal's colour's weight, a channel each.
const FACE_WEIGHT: [f32; 3] = [0.25, 0.25, 0.25];

/// The words a textured vertex has: x, y, z, colour, the normal, a word no element takes, u,
/// v.
const VARYING_STRIDE: u32 = 10;

/// The textured cube's layout: the position and colour to pa0..pa3, the normal to pa4..pa6,
/// u, v to pa8, pa9.
const VARYING_ELEMENTS: [Element; 3] = [
    Element { offset: 0, size: 4, register: 0 },
    Element { offset: 4, size: 3, register: 4 },
    Element { offset: 8, size: 2, register: 8 },
];

/// The texture coordinates of each face's four corners: most of the source, not its edges.
const FACE_UV: [[f32; 2]; 4] = [[0.1, 0.1], [0.9, 0.1], [0.9, 0.9], [0.1, 0.9]];

/// The textured cube's vertices, in its layout.
fn varying_words() -> [u32; 24 * VARYING_STRIDE as usize] {
    let mut words = [0; 24 * VARYING_STRIDE as usize];
    for (v, slot) in words.chunks_mut(VARYING_STRIDE as usize).enumerate() {
        let ([x, y, z], [nx, ny, nz], colour) = lit_vertex(v);
        let [u, w] = FACE_UV[v % 4];
        let f = f32::to_bits;
        slot.copy_from_slice(&[f(x), f(y), f(z), colour, f(nx), f(ny), f(nz), 0x7FC0_0000, f(u), f(w)]);
    }
    words
}

pub const TESTS: [Test; 8] = [
    Test {
        name: "the cube in perspective, depth test, no culling",
        depth: Depth::LESS,
        cull: Cull::None,
        kind: Kind::Plain,
    },
    Test {
        name: "the cube, the clockwise culled, no depth test",
        depth: Depth::OFF,
        cull: Cull::Clockwise,
        kind: Kind::Plain,
    },
    Test {
        name: "the cube, the counterclockwise culled, no depth test",
        depth: Depth::OFF,
        cull: Cull::Counterclockwise,
        kind: Kind::Plain,
    },
    Test {
        name: "the lit cube, a layout of our own, depth test, the clockwise culled",
        depth: Depth::LESS,
        cull: Cull::Clockwise,
        kind: Kind::Lit,
    },
    Test {
        name: "the textured cube, varyings of 3, 2 and 4 floats, a pixel program of our own",
        depth: Depth::LESS,
        cull: Cull::Clockwise,
        kind: Kind::Textured,
    },
    Test {
        name: "a floor through the near and the far plane, no depth test",
        depth: Depth::OFF,
        cull: Cull::None,
        kind: Kind::Floor,
    },
    Test {
        name: "the cube cut open by the near plane, depth test",
        depth: Depth::LESS,
        cull: Cull::None,
        kind: Kind::Near,
    },
    Test {
        name: "a triangle thousands of pixels past the screen",
        depth: Depth::OFF,
        cull: Cull::None,
        kind: Kind::Huge,
    },
];

/// Calls `f` with `test`'s mesh: the cube's 8 vertices and 36 indices, drawn by
/// `programs.plain` with [`matrix`] as its uniforms; lit, its 24 vertices in their layout,
/// drawn by `programs.lit` with [`lit_uniforms`]; textured, by `programs.varying` and
/// `programs.pixel`, sampling `source`.
pub fn with_mesh<R>(test: &Test, programs: &Programs, source: &Surface, f: impl FnOnce(&[Mesh]) -> R) -> R {
    let vertices: [Vertex; 8] = core::array::from_fn(|i| {
        let ([x, y, z], colour) = corner(i);
        Vertex { x, y, z, colour, u: 0.0, v: 0.0 }
    });
    let (plain_indices, lit_indices) = (indices(), lit_indices());
    let (plain_uniforms, lit_uniforms) = (matrix().uniforms(), lit_uniforms());
    let (lit_words, varying_words) = (lit_words(), varying_words());
    let face_weight = FACE_WEIGHT.map(f32::to_bits);
    let textures = [Texture::surface(source)];
    let (clip_vertices, nv, clip_indices, ni, clip_matrix) = clip_geometry(test.kind);
    let clip_vertices: [Vertex; CLIP_VERTICES] = core::array::from_fn(|i| {
        let ([x, y, z], colour) = clip_vertices[i];
        Vertex { x, y, z, colour, u: 0.0, v: 0.0 }
    });
    let clip_uniforms = clip_matrix.uniforms();
    let (program, uniforms, indices, layout): (_, &[u32], &[u16], _) = match test.kind {
        Kind::Plain => (programs.plain, &plain_uniforms, &plain_indices, None),
        Kind::Floor | Kind::Near | Kind::Huge => (programs.plain, &clip_uniforms, &clip_indices[..ni], None),
        Kind::Lit => {
            let layout = Layout { words: &lit_words, stride: LIT_STRIDE, elements: &LIT_ELEMENTS };
            (programs.lit, &lit_uniforms, &lit_indices, Some(layout))
        }
        Kind::Textured => {
            let layout = Layout { words: &varying_words, stride: VARYING_STRIDE, elements: &VARYING_ELEMENTS };
            (programs.varying, &lit_uniforms, &lit_indices, Some(layout))
        }
    };
    let pixel = (test.kind == Kind::Textured).then_some(OwnPixelProgram {
        shader: programs.pixel,
        textures: &textures,
        uniforms: &face_weight,
    });
    let mesh = Mesh {
        vertices: match test.kind {
            Kind::Plain => &vertices,
            Kind::Floor | Kind::Near | Kind::Huge => &clip_vertices[..nv],
            _ => &[],
        },
        indices,
        shading: Shading::Gouraud,
        viewport: Some(VIEWPORT),
        depth: test.depth,
        transform: None,
        colour: None,
        texture: None,
        modulate: false,
        own: None,
        vertex: Some(OwnVertex { program, uniforms }),
        cull: test.cull,
        layout,
        pixel,
        buffers: None,
    };
    f(&[mesh])
}

/// A triangle where it lands: each corner's x, y in pixels and window depth, 1 / w, and its
/// colour (0.0 to 255.0 a channel, red first); textured, its texture coordinates and its
/// normal's colour (0.0 to 1.0).
#[derive(Clone, Copy)]
pub struct Placed {
    pub corners: [(f32, f32, f32, u32); 3],
    pub rw: [f32; 3],
    pub rgb: [[f32; 3]; 3],
    pub uv: [[f32; 2]; 3],
    pub face: [[f32; 3]; 3],
}

/// The most triangles [`placed`] gives: 12, each clipped into at most 3.
pub const MAX_PLACED: usize = 36;

/// A corner as the vertex program gets it: its position, colour (0.0 to 255.0 a channel),
/// texture coordinates and normal's colour; or after the matrix, its clip coordinates.
#[derive(Clone, Copy)]
struct Corner {
    p: [f32; 4],
    rgb: [f32; 3],
    uv: [f32; 2],
    face: [f32; 3],
}

impl Corner {
    /// The point `t` of the way from `self` to `other`, everything linear (as GL clips).
    fn lerp(&self, other: &Corner, t: f32) -> Corner {
        let l = |a: f32, b: f32| a + (b - a) * t;
        Corner {
            p: core::array::from_fn(|i| l(self.p[i], other.p[i])),
            rgb: core::array::from_fn(|i| l(self.rgb[i], other.rgb[i])),
            uv: core::array::from_fn(|i| l(self.uv[i], other.uv[i])),
            face: core::array::from_fn(|i| l(self.face[i], other.face[i])),
        }
    }
}

/// The polygon `poly` (its first `n` corners) clipped to where `distance` is not negative
/// (Sutherland and Hodgman); at most one corner more.
fn clip(poly: &[Corner; 8], n: usize, distance: impl Fn(&[f32; 4]) -> f32) -> ([Corner; 8], usize) {
    let mut out = [poly[0]; 8];
    let mut m = 0;
    for i in 0..n {
        let (a, b) = (&poly[i], &poly[(i + 1) % n]);
        let (da, db) = (distance(&a.p), distance(&b.p));
        if da >= 0.0 {
            out[m] = *a;
            m += 1;
        }
        if (da >= 0.0) != (db >= 0.0) {
            out[m] = a.lerp(b, da / (da - db));
            m += 1;
        }
    }
    (out, m)
}

/// `test`'s triangles as its matrix places them, in drawing order, clipped (under `model`) at
/// the near plane (z ≥ −w) and the far one (z ≤ w), each polygon left a fan; and how many.
/// The plain cube's, or the lit cube's, `model.lit` (its colours lit, or as they are, to show
/// the light makes a difference).
pub fn placed(test: &Test, model: &Model) -> ([Placed; MAX_PLACED], usize) {
    let (plain, lit_indices) = (indices(), lit_indices());
    let (clip_vertices, _, clip_indices, ni, clip_matrix) = clip_geometry(test.kind);
    let (m, count) = match test.kind {
        Kind::Floor | Kind::Near | Kind::Huge => (clip_matrix, ni / 3),
        _ => (matrix(), 12),
    };
    let blank = Placed {
        corners: [(0.0, 0.0, 0.0, 0); 3],
        rw: [0.0; 3],
        rgb: [[0.0; 3]; 3],
        uv: [[0.0; 2]; 3],
        face: [[0.0; 3]; 3],
    };
    let mut out = [blank; MAX_PLACED];
    let mut n = 0;
    for t in 0..count {
        let mut poly = [Corner { p: [0.0; 4], rgb: [0.0; 3], uv: [0.0; 2], face: [0.0; 3] }; 8];
        for (k, c) in poly.iter_mut().take(3).enumerate() {
            let ([x, y, z], rgb) = match test.kind {
                Kind::Plain => {
                    let (position, colour) = corner(plain[3 * t + k] as usize);
                    (position, bytes(colour))
                }
                Kind::Floor | Kind::Near | Kind::Huge => {
                    let (position, colour) = clip_vertices[clip_indices[3 * t + k] as usize];
                    (position, bytes(colour))
                }
                Kind::Lit | Kind::Textured => {
                    let v = lit_indices[3 * t + k] as usize;
                    let (position, normal, colour) = lit_vertex(v);
                    c.uv = FACE_UV[v % 4];
                    c.face = normal.map(|n| n * 0.5 + 0.5);
                    (position, if model.lit { lit_colour(normal, colour) } else { bytes(colour) })
                }
            };
            c.p = m.apply(x, y, z);
            c.rgb = rgb;
        }
        let mut k = 3;
        if model.near {
            (poly, k) = clip(&poly, k, |p| p[2] + p[3]);
        }
        if model.far {
            (poly, k) = clip(&poly, k, |p| p[3] - p[2]);
        }
        for f in 1..k.saturating_sub(1) {
            let mut p = blank;
            for (j, c) in [poly[0], poly[f], poly[f + 1]].iter().enumerate() {
                let [cx, cy, cz, cw] = c.p;
                let (sx, sy) = VIEWPORT.to_pixels(cx / cw, cy / cw);
                let depth = VIEWPORT.near + (1.0 + cz / cw) * (VIEWPORT.far - VIEWPORT.near) * 0.5;
                p.corners[j] = (sx, sy, depth, 0);
                p.rw[j] = 1.0 / cw;
                p.rgb[j] = c.rgb;
                p.uv[j] = c.uv;
                p.face[j] = c.face;
            }
            out[n] = p;
            n += 1;
        }
    }
    (out, n)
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
    /// The lit cube's colours lit (else as they are).
    pub lit: bool,
    /// The textured cube's texel taken (else 1.0 for it).
    pub textured: bool,
    /// Clipped at the near plane.
    pub near: bool,
    /// Clipped at the far plane.
    pub far: bool,
}

/// The models each of [`TESTS`] is checked against, the one it should match first (the
/// check prints the first's wrong pixels).
pub fn models(test: &Test) -> [Model; 2] {
    let model =
        |name, keep, perspective| Model { name, keep, perspective, lit: true, textured: true, near: true, far: true };
    let (front, back) = (
        model("keeps the counterclockwise (the front faces)", Keep::Counterclockwise, true),
        model("keeps the clockwise (the back faces)", Keep::Clockwise, true),
    );
    match test.kind {
        Kind::Plain => {}
        Kind::Lit => {
            return [
                model("lit", Keep::Counterclockwise, true),
                Model { lit: false, ..model("not lit", Keep::Counterclockwise, true) },
            ];
        }
        Kind::Textured => {
            let without = Model { textured: false, ..model("without the texture", Keep::Counterclockwise, true) };
            return [model("textured, lit, the normal's colour added", Keep::Counterclockwise, true), without];
        }
        Kind::Floor => {
            let clipped = model("clipped at the near and the far plane", Keep::All, true);
            return [clipped, Model { far: false, ..model("not clipped at the far plane", Keep::All, true) }];
        }
        Kind::Near => {
            let clipped = model("clipped at the near plane", Keep::All, true);
            return [clipped, Model { near: false, ..model("not clipped at the near plane", Keep::All, true) }];
        }
        Kind::Huge => {
            return [model("perspective correct", Keep::All, true), model("linear on screen", Keep::All, false)];
        }
    }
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
pub fn expected(
    placed: &[Placed],
    test: &Test,
    model: Model,
    texture: (u32, u32),
    x: f32,
    y: f32,
) -> Option<Option<u32>> {
    let depth = test.depth;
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
            for (rgb, w) in p.rgb.iter().zip(w) {
                for (o, c) in out.iter_mut().zip(rgb) {
                    *o += w * c;
                }
            }
            if test.kind == Kind::Textured {
                // The texel where the coordinates point (`None` near a blue square's edge,
                // where the filter decides), times the lit colour, plus the normal's colour
                // times its weight.
                let at = |i: usize| (0..3).map(|k| w[k] * p.uv[k][i]).sum::<f32>();
                let (u, v) = (at(0) * texture.0 as f32, at(1) * texture.1 as f32);
                let edge = |t: f32| {
                    let m = t % 64.0;
                    m < 1.5 || m > 62.5
                };
                if edge(u) || edge(v) {
                    return None;
                }
                let texel =
                    scenes::pattern((u as u32).min(texture.0 - 1), (v as u32).min(texture.1 - 1), texture.0, texture.1);
                for (i, o) in out.iter_mut().enumerate() {
                    let t = if model.textured { ((texel >> (16 - 8 * i)) & 0xFF) as f32 / 255.0 } else { 1.0 };
                    let face: f32 = (0..3).map(|k| w[k] * p.face[k][i]).sum();
                    *o = (t * *o / 255.0 + face * FACE_WEIGHT[i]).clamp(0.0, 1.0) * 255.0;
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
