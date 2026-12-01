//! The triangle scenes `gpu_render_test` draws over the copied source, and the check of each:
//! a reference rasteriser that says, pixel by pixel, which triangle should show and in what
//! colour, with the depth test resolved in drawing order as the ISP does.
//!
//! Every triangle is given in pixels (and depth in normalised device coordinates); with
//! [`VIEWPORT`] it is handed to the GPU as normalised device coordinates that land on those
//! pixels. Pixels within 2 of any triangle's edge are not checked, nor those where two depths
//! are too close to call.

use exynos_5410_rs::drivers::sgx_render::{Affine, ColourAffine, Compare, Cull, Depth, Mesh, OwnPixel, Predicate, Shading, Surface, Vertex, Viewport};
use exynos_5410_rs::drivers::usse::Cond;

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
    /// A grid drawn first, as one mesh: one state, one primitive block.
    pub grid: Option<Grid>,
    /// Then each of these, its own state and primitive block.
    pub triangles: &'static [Spec],
    pub transform: Option<Affine>,
    /// A transform of the colour our own pixel program applies.
    pub colour: Option<ColourAffine>,
    /// Whether the triangles sample the source (our own pixel program, `smp2d`), at texture
    /// coordinates of their own (a varying): here those the corner colours give (red u, green
    /// v, in 1/255), while the colours handed to the GPU are inverted, so that sampling where
    /// the colour points would show.
    pub texture: bool,
    /// With `texture`, the texel multiplied by the colour (both varyings, GLES2's way): the
    /// colour each corner is handed is then its [`tint`], not the scrambled one.
    pub modulate: bool,
    /// Our own pixel program (`sgx_render::OwnPixel`): a test of red − blue into p0, white
    /// where it holds, black elsewhere; or the bitwise instructions on the packed colour.
    pub own: Option<OwnPixel>,
}

/// The predicate scenes' triangles: Gouraud, red − blue going from −255 to 255 across it
/// (zero on a line through it); then flat, red and blue the same (exactly zero).
const SIGNED: [(f32, f32, f32, u32); 3] = [(150.0, 300.0, 0.0, 255), (930.0, 300.0, 0.0, 255 << 16), (540.0, 1100.0, 0.0, 128 | 128 << 16)];
const LEVEL: [(f32, f32, f32, u32); 3] = [(200.0, 1250.0, 0.0, 0x60 | 0x30 << 8 | 0x60 << 16), (880.0, 1250.0, 0.0, 0), (540.0, 1800.0, 0.0, 0)];

/// A predicate scene for `cond`, the black skipped by a branch if `branch`.
const fn predicate_test(name: &'static str, cond: Cond, branch: bool) -> Test {
    Test {
        name,
        viewport: false,
        grid: None,
        triangles: &[
            Spec { corners: SIGNED, shading: Shading::Gouraud, depth: Depth::OFF },
            Spec { corners: LEVEL, shading: Shading::Flat, depth: Depth::OFF },
        ],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: Some(OwnPixel::Predicate(Predicate { cond, branch })),
    }
}

/// The colour a corner of a modulated texture is handed: its red and green swapped (they are
/// its texture coordinates), blue 0x80, so that it is neither those nor constant.
pub fn tint(colour: u32) -> u32 {
    (colour >> 8 & 0xFF) | (colour & 0xFF) << 8 | 0x80 << 16
}

/// A grid of `columns` × `rows` quads, two triangles each, over a rectangle in pixels: the
/// vertices shared between the quads that meet at them, the whole drawn by one primitive block
/// of 6 × `columns` × `rows` indices. Vertex (i, j) has red i / `columns`, green j / `rows`,
/// and blue on every other vertex, so that a triangle given the wrong corners shows in the wrong
/// colours; with `slope` its depth runs from −0.8 at the left edge to 0.8 at the right.
#[derive(Clone, Copy)]
pub struct Grid {
    pub columns: usize,
    pub rows: usize,
    pub left: f32,
    pub top: f32,
    pub width: f32,
    pub height: f32,
    pub slope: bool,
    pub depth: Depth,
}

/// The most quads across and down a [`Grid`] has.
const GRID_MAX: usize = 8;
/// Its most vertices and indices.
const GRID_VERTICES: usize = (GRID_MAX + 1) * (GRID_MAX + 1);
const GRID_INDICES: usize = 6 * GRID_MAX * GRID_MAX;
/// The most triangles a test draws, all told.
pub const MAX_SPECS: usize = 2 * GRID_MAX * GRID_MAX + 2;

impl Grid {
    /// Vertex (`i`, `j`), `i` across: its position in pixels, depth, colour.
    fn corner(&self, i: usize, j: usize) -> (f32, f32, f32, u32) {
        let x = self.left + self.width * i as f32 / self.columns as f32;
        let y = self.top + self.height * j as f32 / self.rows as f32;
        let z = if self.slope { -0.8 + 1.6 * i as f32 / self.columns as f32 } else { 0.0 };
        let r = (i * 255 / self.columns) as u32;
        let g = (j * 255 / self.rows) as u32;
        let b = if (i + j) % 2 == 1 { 0xFF } else { 0 };
        (x, y, z, 0xFF00_0000 | b << 16 | g << 8 | r)
    }

    /// The vertices in index order: row by row.
    fn vertices(&self) -> impl Iterator<Item = (f32, f32, f32, u32)> + '_ {
        (0..=self.rows).flat_map(move |j| (0..=self.columns).map(move |i| self.corner(i, j)))
    }

    /// The indices, three a triangle: each quad's top left, top right, bottom left, then top
    /// right, bottom right, bottom left.
    fn indices(&self) -> impl Iterator<Item = u16> + '_ {
        let n = move |i: usize, j: usize| (j * (self.columns + 1) + i) as u16;
        (0..self.rows).flat_map(move |j| {
            (0..self.columns).flat_map(move |i| [n(i, j), n(i + 1, j), n(i, j + 1), n(i + 1, j), n(i + 1, j + 1), n(i, j + 1)])
        })
    }

    /// Its triangles as the check sees them, in drawing order.
    fn specs(&self) -> impl Iterator<Item = Spec> + '_ {
        let mut indices = self.indices();
        let across = self.columns + 1;
        core::iter::from_fn(move || {
            let mut corner = || indices.next().map(|k| self.corner(k as usize % across, k as usize / across));
            Some(Spec { corners: [corner()?, corner()?, corner()?], shading: Shading::Gouraud, depth: self.depth })
        })
    }
}

/// 6 × 8 quads, 96 triangles from 63 vertices, over most of the viewport.
const GRID: Grid = Grid { columns: 6, rows: 8, left: 140.0, top: 360.0, width: 800.0, height: 1080.0, slope: false, depth: Depth::OFF };
/// The same with its depth sloping from near on the left to far on the right.
const SLOPE: Grid = Grid { slope: true, depth: Depth::LESS, ..GRID };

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

pub const TESTS: [Test; 32] = [
    Test {
        name: "flat, pixels",
        viewport: false,
        grid: None,
        triangles: &[Spec { corners: RGB, shading: Shading::Flat, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "Gouraud, pixels",
        viewport: false,
        grid: None,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "Gouraud, viewport",
        viewport: true,
        grid: None,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "near then far, no depth test (the far one on top)",
        viewport: true,
        grid: None,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::OFF },
            Spec { corners: FAR, shading: Shading::Flat, depth: Depth::OFF },
        ],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "near then far, depth less (the near one on top)",
        viewport: true,
        grid: None,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: FAR, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "intersecting, depth less",
        viewport: true,
        grid: None,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: TILTED, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "our vertex program: Gouraud, turned 30 degrees and scaled 0.7",
        viewport: true,
        grid: None,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: Some(TURN),
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "our vertex program: intersecting, depth less, turned -20 degrees and scaled 0.9",
        viewport: true,
        grid: None,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: TILTED, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: Some(TILT),
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "our pixel program: Gouraud through floats, unchanged",
        viewport: true,
        grid: None,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: Some(IDENTITY),
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "our pixel and vertex programs: Gouraud graded, turned 30 degrees",
        viewport: true,
        grid: None,
        triangles: &[Spec { corners: RGB, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: Some(TURN),
        colour: Some(GRADE),
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "our pixel program: intersecting, depth less, inverted",
        viewport: true,
        grid: None,
        triangles: &[
            Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS },
            Spec { corners: TILTED, shading: Shading::Flat, depth: Depth::LESS },
        ],
        transform: None,
        colour: Some(INVERT),
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "our texture sample: the source mirrored",
        viewport: true,
        grid: None,
        triangles: &[Spec { corners: MIRRORED, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: None,
        colour: None,
        texture: true,
        modulate: false,
        own: None,
    },
    Test {
        name: "our texture sample and vertex program: the source mirrored, turned 30 degrees",
        viewport: true,
        grid: None,
        triangles: &[Spec { corners: MIRRORED, shading: Shading::Gouraud, depth: Depth::OFF }],
        transform: Some(TURN),
        colour: None,
        texture: true,
        modulate: false,
        own: None,
    },
    Test {
        name: "one primitive block: a grid of 96 triangles from 63 shared vertices",
        viewport: true,
        grid: Some(GRID),
        triangles: &[],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "one primitive block and our vertex program: the grid turned 30 degrees",
        viewport: true,
        grid: Some(GRID),
        triangles: &[],
        transform: Some(TURN),
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    Test {
        name: "texture coordinates as a varying: the source over the grid, turned 30 degrees",
        viewport: true,
        grid: Some(GRID),
        triangles: &[],
        transform: Some(TURN),
        colour: None,
        texture: true,
        modulate: false,
        own: None,
    },
    Test {
        name: "the colour and a texture together: the source over the grid times its colours, turned 30 degrees",
        viewport: true,
        grid: Some(GRID),
        triangles: &[],
        transform: Some(TURN),
        colour: None,
        texture: true,
        modulate: true,
        own: None,
    },
    Test {
        name: "one primitive block: the grid sloping in depth, then the near triangle, depth less",
        viewport: true,
        grid: Some(SLOPE),
        triangles: &[Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS }],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: None,
    },
    predicate_test("predicate, red − blue > 0 (vadd.tgt)", Cond::Gt, false),
    predicate_test("predicate, red − blue ≥ 0 (vadd.tge)", Cond::Ge, false),
    predicate_test("predicate, red − blue = 0 (vadd.teq)", Cond::Eq, false),
    predicate_test("predicate, red − blue < 0 (vadd.tlt)", Cond::Lt, false),
    predicate_test("predicate, red − blue ≤ 0 (vadd.tle)", Cond::Le, false),
    predicate_test("predicate, red − blue ≠ 0 (vadd.tne)", Cond::Ne, false),
    predicate_test("branch, red − blue > 0 (vadd.tgt, p0 br)", Cond::Gt, true),
    predicate_test("branch, red − blue ≥ 0 (vadd.tge, p0 br)", Cond::Ge, true),
    predicate_test("branch, red − blue = 0 (vadd.teq, p0 br)", Cond::Eq, true),
    predicate_test("branch, red − blue < 0 (vadd.tlt, p0 br)", Cond::Lt, true),
    predicate_test("branch, red − blue ≤ 0 (vadd.tle, p0 br)", Cond::Le, true),
    predicate_test("branch, red − blue ≠ 0 (vadd.tne, p0 br)", Cond::Ne, true),
    Test {
        name: "bitwise: red (rol, and, shr, or), green 0xff − blue (xor), blue's top bit spread over blue (shl, asr)",
        viewport: false,
        grid: None,
        triangles: &[
            Spec { corners: SIGNED, shading: Shading::Gouraud, depth: Depth::OFF },
            Spec { corners: LEVEL, shading: Shading::Flat, depth: Depth::OFF },
        ],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: Some(OwnPixel::Bitwise),
    },
    Test {
        name: "integer: red, blue 0xff − each (isubu16), green 3 × (green >> 2) (imul16), joined by imae",
        viewport: false,
        grid: None,
        triangles: &[
            Spec { corners: SIGNED, shading: Shading::Gouraud, depth: Depth::OFF },
            Spec { corners: LEVEL, shading: Shading::Flat, depth: Depth::OFF },
        ],
        transform: None,
        colour: None,
        texture: false,
        modulate: false,
        own: Some(OwnPixel::Integer),
    },
];

/// The animation's frames (`gpu_render_test`'s `animate`): the source over the grid times its
/// colours, as the last of [`TESTS`] but one, turned a little further each frame.
pub const ANIMATED: Test = Test {
    name: "animation: the source over the grid times its colours, turning",
    viewport: true,
    grid: Some(GRID),
    triangles: &[],
    transform: None,
    colour: None,
    texture: true,
    modulate: true,
    own: None,
};

/// Frame `frame` of `frames` of the animation: [`ANIMATED`] turned `frame` / `frames` of a
/// full turn and scaled by 0.7 about the viewport's centre.
pub fn animated(frame: u32, frames: u32) -> Test {
    let (sin, cos) = sin_cos(2.0 * core::f32::consts::PI * frame as f32 / frames as f32);
    Test { transform: Some(Affine::rotate_scale(sin, cos, 0.7, 0.0, 0.0)), ..ANIMATED }
}

/// The sine and cosine of `angle` radians, without `libm`: the angle brought into −π/4..π/4
/// by quarter turns, then the Taylor series to the 9th power (an error below 1e-7 there).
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

/// The depth buffer's renders, each its own kick: the near red triangle, then the far blue one
/// over it. With the near one's depth loaded, the blue one shows only where the red one is not,
/// though the red one is no longer drawn.
pub const DEPTH_NEAR: Test = Test {
    name: "the near triangle, its depth stored",
    viewport: true,
    grid: None,
    triangles: &[Spec { corners: NEAR, shading: Shading::Flat, depth: Depth::LESS }],
    transform: None,
    colour: None,
    texture: false,
    modulate: false,
    own: None,
};
/// See [`DEPTH_NEAR`].
pub const DEPTH_FAR: Test = Test {
    name: "the far triangle",
    viewport: true,
    grid: None,
    triangles: &[Spec { corners: FAR, shading: Shading::Flat, depth: Depth::LESS }],
    transform: None,
    colour: None,
    texture: false,
    modulate: false,
    own: None,
};

/// The window depth the near triangle stores (z −0.5 through [`VIEWPORT`]'s range).
pub fn near_depth() -> f32 {
    window_depth(-0.5)
}

/// Calls `f` with the GPU's meshes for `test`: the grid as one, then each triangle as one of
/// three indices; positions in pixels (depth as a window depth, 0.5 + z / 2, which the clear's
/// MTE state takes as it is), or normalised device coordinates through [`VIEWPORT`]; `source`
/// the surface a textured test samples.
pub fn with_meshes<R>(test: &Test, source: &Surface, f: impl FnOnce(&[Mesh]) -> R) -> R {
    let vertex = |(x, y, z, colour): (f32, f32, f32, u32)| {
        // Textured: the coordinates from red and green, the colour itself scrambled.
        let (u, v, colour) = if test.texture {
            let handed = if test.modulate { tint(colour) } else { !colour };
            ((colour & 0xFF) as f32 / 255.0, ((colour >> 8) & 0xFF) as f32 / 255.0, handed)
        } else {
            (0.0, 0.0, colour)
        };
        if test.viewport {
            let (x, y) = VIEWPORT.from_pixels(x, y);
            Vertex { x, y, z, colour, u, v }
        } else {
            Vertex { x, y, z: window_depth(z), colour, u, v }
        }
    };
    let zero = Vertex { x: 0.0, y: 0.0, z: 0.0, colour: 0, u: 0.0, v: 0.0 };
    let mut grid_vertices = [zero; GRID_VERTICES];
    let mut grid_indices = [0u16; GRID_INDICES];
    let mut triangle_vertices = [[zero; 3]; 2];
    for (slot, spec) in triangle_vertices.iter_mut().zip(test.triangles) {
        *slot = spec.corners.map(vertex);
    }
    let mut v = 0;
    let mut k = 0;
    if let Some(grid) = &test.grid {
        for (slot, corner) in grid_vertices.iter_mut().zip(grid.vertices()) {
            *slot = vertex(corner);
            v += 1;
        }
        for (slot, index) in grid_indices.iter_mut().zip(grid.indices()) {
            *slot = index;
            k += 1;
        }
    }
    let mesh = |vertices, indices, shading, depth| Mesh {
        vertices,
        indices,
        shading,
        viewport: test.viewport.then_some(VIEWPORT),
        depth,
        transform: test.transform,
        colour: test.colour,
        texture: test.texture.then_some(*source),
        modulate: test.modulate,
        own: test.own,
        vertex: None,
        cull: Cull::None,
        layout: None,
        pixel: None,
        buffers: None,
    };
    let mut meshes = [mesh(&[], &[], Shading::Flat, Depth::OFF); 3];
    let mut n = 0;
    if let Some(grid) = &test.grid {
        meshes[0] = mesh(&grid_vertices[..v], &grid_indices[..k], Shading::Gouraud, grid.depth);
        n = 1;
    }
    for (vertices, spec) in triangle_vertices.iter().zip(test.triangles) {
        meshes[n] = mesh(vertices, &[0, 1, 2], spec.shading, spec.depth);
        n += 1;
    }
    f(&meshes[..n])
}

/// `test`'s triangles in drawing order (the grid's, then the others) where they should land on
/// screen: with the transform applied to the corners (through normalised device coordinates).
pub fn placed(test: &Test) -> ([Spec; MAX_SPECS], usize) {
    let blank = Spec { corners: [(0.0, 0.0, 0.0, 0); 3], shading: Shading::Flat, depth: Depth::OFF };
    let mut out = [blank; MAX_SPECS];
    let grid = test.grid.iter().flat_map(|g| g.specs());
    let mut n = 0;
    for (slot, spec) in out.iter_mut().zip(grid.chain(test.triangles.iter().copied())) {
        *slot = spec;
        if let Some(t) = &test.transform {
            for c in slot.corners.iter_mut() {
                let (x, y) = VIEWPORT.from_pixels(c.0, c.1);
                let (x, y) = t.apply(x, y);
                (c.0, c.1) = VIEWPORT.to_pixels(x, y);
            }
        }
        n += 1;
    }
    (out, n)
}

/// Copies into `out`, in order, those of `specs` that reach within 3 pixels of line `y` (those
/// [`expected_over`] can find a pixel of the line inside or near); returns how many.
pub fn reaching(specs: &[Spec], y: f32, out: &mut [Spec; MAX_SPECS]) -> usize {
    let mut n = 0;
    for spec in specs {
        let c = &spec.corners;
        let (y0, y1) = (c[0].1.min(c[1].1).min(c[2].1), c[0].1.max(c[1].1).max(c[2].1));
        if y >= y0 - 3.0 && y <= y1 + 3.0 {
            out[n] = *spec;
            n += 1;
        }
    }
    n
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
pub fn inside(c: &[(f32, f32, f32, u32); 3], x: f32, y: f32) -> f32 {
    // Well outside the bounding box: no need for the distances (only the sign and whether
    // within 2 of an edge matter).
    let (x0, x1) = (c[0].0.min(c[1].0).min(c[2].0), c[0].0.max(c[1].0).max(c[2].0));
    let (y0, y1) = (c[0].1.min(c[1].1).min(c[2].1), c[0].1.max(c[1].1).max(c[2].1));
    if x < x0 - 3.0 || x > x1 + 3.0 || y < y0 - 3.0 || y > y1 + 3.0 {
        return -3.0;
    }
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
pub fn weights(c: &[(f32, f32, f32, u32); 3], x: f32, y: f32) -> [f32; 3] {
    let area = (c[1].0 - c[0].0) * (c[2].1 - c[0].1) - (c[2].0 - c[0].0) * (c[1].1 - c[0].1);
    let w1 = ((x - c[0].0) * (c[2].1 - c[0].1) - (c[2].0 - c[0].0) * (y - c[0].1)) / area;
    let w2 = ((c[1].0 - c[0].0) * (y - c[0].1) - (x - c[0].0) * (c[1].1 - c[0].1)) / area;
    [1.0 - w1 - w2, w1, w2]
}

/// The colour of `spec` at (`x`, `y`), 0xRRGGBB as the framebuffer holds it: the first
/// corner's when flat, the corners blended by weight with Gouraud; then `grade` applied in
/// 0.0..1.0 and clamped. With `texture` (the source's size), the source's pattern where the
/// texture coordinates (the corners' red and green, always interpolated) point, or `None`
/// within 1.5 texels of a blue square's edge (where the filter decides).
fn colour(spec: &Spec, grade: Option<&ColourAffine>, texture: Option<(u32, u32, bool)>, own: Option<OwnPixel>, x: f32, y: f32) -> Option<u32> {
    let w = match spec.shading {
        Shading::Flat if texture.is_none() => [1.0, 0.0, 0.0],
        _ => weights(&spec.corners, x, y),
    };
    let mut out = [0.0f32; 3];
    for (corner, w) in spec.corners.iter().zip(w) {
        for (i, o) in out.iter_mut().enumerate() {
            *o += w * ((corner.3 >> (8 * i)) & 0xFF) as f32;
        }
    }
    if own == Some(OwnPixel::Bitwise) {
        // sgx_render::BITWISE_PIXEL_CORE. Blue's top bit decides blue: not checked where
        // interpolated blue is within 2 of 0x80 (the iterator's rounding decides there).
        if spec.shading == Shading::Gouraud && (out[2] - 127.5).abs() < 2.0 {
            return None;
        }
        let [r, _, b] = out.map(|v| (v + 0.5).clamp(0.0, 255.0) as u32);
        let top = if b >= 0x80 { 0xFF } else { 0 };
        return Some(r << 16 | (0xFF - b) << 8 | top);
    }
    if own == Some(OwnPixel::Integer) {
        // sgx_render::INTEGER_PIXEL_CORE. Green is exact (0 across the Gouraud triangle).
        let [r, g, b] = out.map(|v| (v + 0.5).clamp(0.0, 255.0) as u32);
        return Some((0xFF - r) << 16 | 3 * (g >> 2) << 8 | (0xFF - b));
    }
    if let Some(OwnPixel::Predicate(Predicate { cond, .. })) = own {
        // red − blue in 1/255; interpolated, not checked within 2 of zero (the iterator's
        // rounding decides there), flat it is exactly zero where red and blue are the same.
        let d = out[0] - out[2];
        if spec.shading == Shading::Gouraud && d.abs() < 2.0 {
            return None;
        }
        let holds = match cond {
            Cond::Gt => d > 0.0,
            Cond::Ge => d >= 0.0,
            Cond::Eq => d == 0.0,
            Cond::Lt => d < 0.0,
            Cond::Le => d <= 0.0,
            Cond::Ne => d != 0.0,
        };
        return Some(if holds { 0xFF_FFFF } else { 0 });
    }
    if let Some((width, height, modulate)) = texture {
        let (u, v) = (out[0] / 255.0 * width as f32, out[1] / 255.0 * height as f32);
        let edge = |t: f32| {
            let m = t % 64.0;
            m < 1.5 || m > 62.5
        };
        if edge(u) || edge(v) {
            return None;
        }
        let (u, v) = ((u as u32).min(width - 1), (v as u32).min(height - 1));
        let texel = pattern(u, v, width, height);
        if !modulate {
            return Some(texel);
        }
        // Times the corners' tints, interpolated: tint byte i (as out[i]: 0 red) on the
        // framebuffer's red, green, blue.
        let mut product = 0;
        for i in 0..3 {
            let tint: f32 = spec.corners.iter().zip(w).map(|(c, w)| w * (tint(c.3) >> (8 * i) & 0xFF) as f32).sum();
            let channel = (texel >> (16 - 8 * i)) & 0xFF;
            let v = (channel as f32 * tint / 255.0 + 0.5).clamp(0.0, 255.0) as u32;
            product |= v << (16 - 8 * i);
        }
        return Some(product);
    }
    if let Some(g) = grade {
        for (i, o) in out.iter_mut().enumerate() {
            *o = (g.scale[i] * (*o / 255.0) + g.bias[i]).clamp(0.0, 1.0) * 255.0;
        }
    }
    let [r, g, b] = out.map(|v| (v + 0.5).clamp(0.0, 255.0) as u32);
    Some(r << 16 | g << 8 | b)
}

pub fn passes(compare: Compare, depth: f32, there: f32) -> bool {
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
/// the source's size if the triangles sample it, `own` the test's own pixel program.
/// The depth left by `carried` (drawn in earlier renders, their colour gone) is loaded first.
pub fn expected_over(
    carried: &[Spec],
    specs: &[Spec],
    grade: Option<&ColourAffine>,
    texture: Option<(u32, u32, bool)>,
    own: Option<OwnPixel>,
    x: f32,
    y: f32,
) -> Option<Option<u32>> {
    let mut depth = 1.0; // ISPBgObjDepth: what the background object leaves
    for spec in carried {
        let d = inside(&spec.corners, x, y);
        if d.abs() <= 2.0 {
            return None;
        }
        if d < 0.0 {
            continue;
        }
        let w = weights(&spec.corners, x, y);
        let z = window_depth(w[0] * spec.corners[0].2 + w[1] * spec.corners[1].2 + w[2] * spec.corners[2].2);
        if passes(spec.depth.compare, z, depth) && spec.depth.write {
            depth = z;
        }
    }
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
            // The iterators give the colour at the pixel's top left corner, not its centre
            // (measured: the grid turned 30 degrees, where blue changes 2.7 a pixel, matched
            // exactly at the corner and off by 3 at the centre); coverage is at the centre.
            shown = Some(colour(spec, grade, texture, own, x - 0.5, y - 0.5)?);
            if spec.depth.write {
                depth = z;
            }
        }
    }
    Some(shown)
}
