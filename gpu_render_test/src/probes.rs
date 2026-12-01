//! Probes: pixel programs of constants, each leaving one 32-bit result in pa0 (the pixel's
//! packed colour), drawn as small flat triangles, 16 to a scene, and read back at one pixel
//! each: what an instruction does, measured on the GPU, many in one run.
//!
//! The values: F32 1.0 0x3f800000, −2.0 0xc0000000, 0.5 0x3f000000, 2.0 0x40000000, 3.0
//! 0x40400000, 300.0 0x43960000, −3.0 0xc0400000, 1.5 0x3fc00000, 2.5 0x40200000, 1000.0
//! 0x447a0000, 70000.0 0x47886000, −1.0 0xbf800000; F16 1.0 0x3c00, −2.0 0xc000, 0.5 0x3800,
//! 2.0 0x4000.
//!
//! Measured (docs/gpu-render.md, "Packs"): float to integer rounds to the nearest, ties to
//! even (1.5 to 2, 2.5 to 2), and saturates; C10 is a signed 10-bit lane, 1.0 = 0xff.
//!
//! And dual issue (docs/gpu-render.md, "Dual issue"): a pair's two operations read the
//! internal registers as they were before it; they keep their values between instructions;
//! a vector source from the unified store is four registers (F32) or two (F16); frsq and flog
//! are a few ulp off.
//!
//! And w1[21] of a repeated `mov` (libGLESv2 sets it, libusc does not): the same three copies
//! either way.
//!
//! And `imae`'s carry: out of the 32-bit sum (`.cout`) into i0 or i1, back in (`.cin`) as 1.
//! And `ima16`'s bytes: `.lo`/`.hi` each lane's low or high byte, `.s8` sign-extended, `.o8`
//! the byte − 128.

use exynos_5410_rs::drivers::sgx_render::{Cull, Depth, Mesh, OwnPixel, Shading, Vertex};

/// A probe: what it tests, its code (constants into r0..r7, the result into pa0), and the
/// word pa0 should hold.
#[derive(Clone, Copy)]
pub struct Probe {
    pub name: &'static str,
    pub code: &'static str,
    pub expected: u32,
}

/// Probes a scene.
pub const PER_SCENE: usize = 16;

/// Every probe: the hand-written ones, then those `build.rs` compiled ([`COMPILED`]).
pub const PROBES: [Probe; HAND.len() + COMPILED.len()] = {
    let mut all = [HAND[0]; HAND.len() + COMPILED.len()];
    let mut k = 0;
    while k < all.len() {
        all[k] = if k < HAND.len() { HAND[k] } else { COMPILED[k - HAND.len()] };
        k += 1;
    }
    all
};

// The compiled probes (`COMPILED`) and pixel programs, from `build.rs`.
include!(concat!(env!("OUT_DIR"), "/compiled.rs"));

const HAND: [Probe; 113] = [
    Probe {
        name: "vpckf16f32 1.0, -2.0 into lanes x, y",
        code: "limm.skipinv r0, #0x3f800000\nlimm.skipinv r1, #0xc0000000\nlimm.skipinv pa0, #0\nvpckf16f32.skipinv pa0.xy, r0, r2, xyzw",
        expected: 0xc000_3c00,
    },
    Probe {
        name: "vpckf16f32 1.0 (x) into lane y alone",
        code: "limm.skipinv r0, #0x3f800000\nlimm.skipinv pa0, #0x55555555\nvpckf16f32.skipinv pa0.y, r0, r2, xxxx",
        expected: 0x3c00_5555,
    },
    Probe {
        name: "vpckf32f16 lanes x, y: the first float",
        code: "limm.skipinv r2, #0xc0003c00\nlimm.skipinv r3, #0\nvpckf32f16.skipinv r4.xy, r2, xyzw\nmov.skipinv pa0, r4",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "vpckf32f16 lanes x, y: the second float",
        code: "limm.skipinv r2, #0xc0003c00\nlimm.skipinv r3, #0\nvpckf32f16.skipinv r4.xy, r2, xyzw\nmov.skipinv pa0, r5",
        expected: 0xc000_0000,
    },
    Probe {
        name: "vpckf32f16 lanes z, w (the pair's second register): the first float",
        code: "limm.skipinv r2, #0\nlimm.skipinv r3, #0x40003800\nvpckf32f16.skipinv r4.xy, r2, zwzw\nmov.skipinv pa0, r4",
        expected: 0x3f00_0000,
    },
    Probe {
        name: "vpckf32f16 lanes z, w: the second float",
        code: "limm.skipinv r2, #0\nlimm.skipinv r3, #0x40003800\nvpckf32f16.skipinv r4.xy, r2, zwzw\nmov.skipinv pa0, r5",
        expected: 0x4000_0000,
    },
    Probe {
        name: "vpcku8f32 unscaled 3.0, 300.0",
        code: "limm.skipinv r0, #0x40400000\nlimm.skipinv r1, #0x43960000\nlimm.skipinv pa0, #0\nvpcku8f32.skipinv pa0.xy, r0, r2, xyzw",
        expected: 0x0000_ff03,
    },
    Probe {
        name: "vpcku8f32 unscaled -3.0, 2.5 (to 0; to the even 2)",
        code: "limm.skipinv r0, #0xc0400000\nlimm.skipinv r1, #0x40200000\nlimm.skipinv pa0, #0\nvpcku8f32.skipinv pa0.xy, r0, r2, xyzw",
        expected: 0x0000_0200,
    },
    Probe {
        name: "vpcks8f32 scaled -1.0, 1.0",
        code: "limm.skipinv r0, #0xbf800000\nlimm.skipinv r1, #0x3f800000\nlimm.skipinv pa0, #0\nvpcks8f32.skipinv.scale pa0.xy, r0, r2, xyzw",
        expected: 0x0000_7f81,
    },
    Probe {
        name: "vpcko8f32 scaled 0.0, 1.0",
        code: "limm.skipinv r0, #0\nlimm.skipinv r1, #0x3f800000\nlimm.skipinv pa0, #0\nvpcko8f32.skipinv.scale pa0.xy, r0, r2, xyzw",
        expected: 0x0000_ff80,
    },
    Probe {
        name: "vpcku16f32 unscaled 1000.0, 70000.0",
        code: "limm.skipinv r0, #0x447a0000\nlimm.skipinv r1, #0x47886000\nlimm.skipinv pa0, #0\nvpcku16f32.skipinv pa0.xy, r0, r2, xyzw",
        expected: 0xffff_03e8,
    },
    Probe {
        name: "vpcks16f32 unscaled -3.0, 1.5 (to the nearest: 2)",
        code: "limm.skipinv r0, #0xc0400000\nlimm.skipinv r1, #0x3fc00000\nlimm.skipinv pa0, #0\nvpcks16f32.skipinv pa0.xy, r0, r2, xyzw",
        expected: 0x0002_fffd,
    },
    Probe {
        name: "vpcku16f32 scaled 0.5, 1.0",
        code: "limm.skipinv r0, #0x3f000000\nlimm.skipinv r1, #0x3f800000\nlimm.skipinv pa0, #0\nvpcku16f32.skipinv.scale pa0.xy, r0, r2, xyzw",
        expected: 0xffff_8000,
    },
    Probe {
        name: "vpcks16f32 scaled -1.0, 0.5",
        code: "limm.skipinv r0, #0xbf800000\nlimm.skipinv r1, #0x3f000000\nlimm.skipinv pa0, #0\nvpcks16f32.skipinv.scale pa0.xy, r0, r2, xyzw",
        expected: 0x4000_8001,
    },
    Probe {
        name: "vpckf32u16 lane x of 0x000303e8",
        code: "limm.skipinv r2, #0x000303e8\nvpckf32u16.skipinv r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0x447a_0000,
    },
    Probe {
        name: "vpckf32u16 lane y of 0x000303e8",
        code: "limm.skipinv r2, #0x000303e8\nvpckf32u16.skipinv r4.x, r2, yyyy\nmov.skipinv pa0, r4",
        expected: 0x4040_0000,
    },
    Probe {
        name: "vpckf32s16 0xfffd",
        code: "limm.skipinv r2, #0x0000fffd\nvpckf32s16.skipinv r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0xc040_0000,
    },
    Probe {
        name: "vpckf32s8 scaled 0x81",
        code: "limm.skipinv r2, #0x00007f81\nvpckf32s8.skipinv.scale r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0xbf80_0000,
    },
    Probe {
        name: "vpckf32o8 scaled 0x80",
        code: "limm.skipinv r2, #0x00000080\nvpckf32o8.skipinv.scale r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "vpcku8u8 0x44332211 by yxyx",
        code: "limm.skipinv r2, #0x44332211\nlimm.skipinv pa0, #0\nvpcku8u8.skipinv pa0, r2, yxyx",
        expected: 0x1122_1122,
    },
    Probe {
        name: "vpcku8u16 0x0045, 0x0123",
        code: "limm.skipinv r2, #0x01230045\nlimm.skipinv pa0, #0\nvpcku8u16.skipinv pa0.xy, r2, xyxy",
        expected: 0x0000_ff45,
    },
    Probe {
        name: "vpcku8s16 -5, 300",
        code: "limm.skipinv r2, #0x012cfffb\nlimm.skipinv pa0, #0\nvpcku8s16.skipinv pa0.xy, r2, xyxy",
        expected: 0x0000_ff00,
    },
    Probe {
        name: "vpcks16u8 0xf0 into lane x",
        code: "limm.skipinv r2, #0x000000f0\nlimm.skipinv pa0, #0x55555555\nvpcks16u8.skipinv pa0.x, r2, xxxx",
        expected: 0x5555_00f0,
    },
    Probe {
        name: "vpckc10f32 scaled 1.0, 0.5 (10-bit lanes, 1.0 is 0xff)",
        code: "limm.skipinv r0, #0x3f800000\nlimm.skipinv r1, #0x3f000000\nlimm.skipinv pa0, #0\nvpckc10f32.skipinv.scale pa0.xy, r0, r2, xyzw",
        expected: 0x0002_00ff,
    },
    Probe {
        name: "vpckf32c10 scaled 0x3ff (signed: -1/255)",
        code: "limm.skipinv r2, #0x000003ff\nlimm.skipinv r3, #0\nvpckf32c10.skipinv.scale r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0xbb80_8081,
    },
    Probe {
        name: "vpckf16u8 scaled 0xff, 0x80",
        code: "limm.skipinv r2, #0x000080ff\nlimm.skipinv pa0, #0\nvpckf16u8.skipinv.scale pa0.xy, r2, xyzw",
        expected: 0x3804_3c00,
    },
    Probe {
        name: "vpcku8f16 scaled 0.5, 1.0",
        code: "limm.skipinv r2, #0x3c003800\nlimm.skipinv r3, #0\nlimm.skipinv pa0, #0\nvpcku8f16.skipinv.scale pa0.xy, r2, xyzw",
        expected: 0x0000_ff80,
    },
    Probe {
        name: "vpckf16f16 lanes swapped",
        code: "limm.skipinv r2, #0xc0003c00\nlimm.skipinv r3, #0\nlimm.skipinv pa0, #0\nvpckf16f16.skipinv pa0.xy, r2, yxzw",
        expected: 0x3c00_c000,
    },
    Probe {
        name: "vpckf32c10 scaled 0x0ff (1.0)",
        code: "limm.skipinv r2, #0x000000ff\nlimm.skipinv r3, #0\nvpckf32c10.skipinv.scale r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "vpckf32c10 scaled 0x200 (the least: -2.0, not -512/255)",
        code: "limm.skipinv r2, #0x00000200\nlimm.skipinv r3, #0\nvpckf32c10.skipinv.scale r4.x, r2, xxxx\nmov.skipinv pa0, r4",
        expected: 0xc000_0000,
    },
    Probe {
        name: "vpckc10f32 scaled -1.0 (-255 in 10 bits)",
        code: "limm.skipinv r0, #0xbf800000\nlimm.skipinv pa0, #0\nvpckc10f32.skipinv.scale pa0.x, r0, r2, xyzw",
        expected: 0x0000_0301,
    },
    Probe {
        name: "pair: i0 = r0..r3 (1, 2, 3, 0.5) by vmov4, read back by vmov4 r4, i0: r4 (x)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmov4.skipinv r4, i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "pair: the same, r5 (y)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmov4.skipinv r4, i0 + frcp i1, r0.x
mov.skipinv pa0, r5",
        expected: 0x4000_0000,
    },
    Probe {
        name: "pair: i0.zwzw read back: r4 (z: r2, a vector source four registers)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmov4.skipinv r4, i0.zwzw + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x4040_0000,
    },
    Probe {
        name: "pair: i0.zwzw read back: r5 (w: r3)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmov4.skipinv r4, i0.zwzw + frcp i1, r0.x
mov.skipinv pa0, r5",
        expected: 0x3f00_0000,
    },
    Probe {
        name: "pair: frcp i0.y (2.0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
frcp.skipinv r4, i0.y + vmov4 i1, r0
mov.skipinv pa0, r4",
        expected: 0x3f00_0000,
    },
    Probe {
        name: "pair: frsq i0.w (0.5): √2 less 2 ulp",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
frsq.skipinv r4, i0.w + vmov4 i1, r0
mov.skipinv pa0, r4",
        expected: 0x3fb5_04f1,
    },
    Probe {
        name: "pair: fexp i0.z (3.0), three lanes",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
fexp.skipinv r4, i0.z + vmov3 i1, r0
mov.skipinv pa0, r4",
        expected: 0x4100_0000,
    },
    Probe {
        name: "pair: flog i0.y (2.0): 1 and 2 ulp",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
flog.skipinv r4, i0.y + vmov3 i1, r0
mov.skipinv pa0, r4",
        expected: 0x3f80_0002,
    },
    Probe {
        name: "pair: fmad i0.y * i0.z + i0.x (7)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
fmad.skipinv r4, i0.y, i0.z, i0.x + vmov3 i1, r0
mov.skipinv pa0, r4",
        expected: 0x40e0_0000,
    },
    Probe {
        name: "pair: fmul i0.y * i0.z (6)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
fmul.skipinv r4, i0.y, i0.z + vmov3 i1, r0
mov.skipinv pa0, r4",
        expected: 0x40c0_0000,
    },
    Probe {
        name: "pair: fadd i0.y + i0.z (5)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
fadd.skipinv r4, i0.y, i0.z + vmov3 i1, r0
mov.skipinv pa0, r4",
        expected: 0x40a0_0000,
    },
    Probe {
        name: "pair: fsubflr i0.z, i0.w (3 - floor(0.5))",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
fsubflr.skipinv r4, i0.z, i0.w + vmov3 i1, r0
mov.skipinv pa0, r4",
        expected: 0x4040_0000,
    },
    Probe {
        name: "pair: vdp4 i0, i0 (14.25)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vdp4.skipinv r4, i0, i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x4164_0000,
    },
    Probe {
        name: "pair: vdp4 i0, -i0 (GPI1's negate)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vdp4.skipinv r4, i0, -i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0xc164_0000,
    },
    Probe {
        name: "pair: vdp3 i0, i0 (14)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vdp3.skipinv r4, i0, i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x4160_0000,
    },
    Probe {
        name: "pair: vmul3 i0, i0: r5 (y: 4)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmul3.skipinv r4, i0, i0 + frcp i1, r0.x
mov.skipinv pa0, r5",
        expected: 0x4080_0000,
    },
    Probe {
        name: "pair: vmov4 i0 <- 5 + fmul i0.x * i0.x: the second reads i0 before (1) or after (25)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
limm.skipinv r4, #0x40a00000
limm.skipinv r5, #0x40c00000
vmov4.skipinv i0, r4 + fmul r6, i0.x, i0.x
mov.skipinv pa0, r6",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "pair: frcp i0.y + vmov4 i0 <- 5, 6: the first reads i0 before (0.5) or after (1/6)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
limm.skipinv r4, #0x40a00000
limm.skipinv r5, #0x40c00000
frcp.skipinv r6, i0.y + vmov4 i0, r4
mov.skipinv pa0, r6",
        expected: 0x3f00_0000,
    },
    Probe {
        name: "pair: i0 written by one pair, read by the next (5)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
limm.skipinv r4, #0x40a00000
limm.skipinv r5, #0x40c00000
vmov4.skipinv i0, r4 + fmul r6, i0.x, i0.x
vmov4.skipinv r4, i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x40a0_0000,
    },
    Probe {
        name: "pair .f16: i0 = halves 1, 2 | 3, 0.5; read back as F32: x",
        code: "limm.skipinv r0, #0x40003c00
limm.skipinv r1, #0x38004200
vmov4.skipinv.f16 i0, r0 + frcp r6, i1.x
vmov4.skipinv r4, i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "pair .f16: the same, z",
        code: "limm.skipinv r0, #0x40003c00
limm.skipinv r1, #0x38004200
vmov4.skipinv.f16 i0, r0 + frcp r6, i1.x
vmov4.skipinv r4, i0.zwzw + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x4040_0000,
    },
    Probe {
        name: "pair .f16: i0 (1, 2, 3, 0.5) to the unified store as halves: r4",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmov4.skipinv.f16 r4, i0 + frcp i1, r0.x
mov.skipinv pa0, r4",
        expected: 0x4000_3c00,
    },
    Probe {
        name: "pair .f16: the same, r5",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
vmov4.skipinv i0, r0 + frcp r6, i1.x
vmov4.skipinv.f16 r4, i0 + frcp i1, r0.x
mov.skipinv pa0, r5",
        expected: 0x3800_4200,
    },
    Probe {
        name: "mov.rpt3 r0, r4 as libusc writes it (w1[21] clear): r0",
        code: "limm.skipinv r0, #0xaaaaaaaa\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r2, #0xaaaaaaaa\nlimm.skipinv r4, #0x11111111\nlimm.skipinv r5, #0x22222222\nlimm.skipinv r6, #0x33333333\nmov.skipinv.rpt3 r0, r4\nmov.skipinv pa0, r0",
        expected: 0x1111_1111,
    },
    Probe {
        name: "mov.rpt3 r0, r4 as libusc writes it (w1[21] clear): r1",
        code: "limm.skipinv r0, #0xaaaaaaaa\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r2, #0xaaaaaaaa\nlimm.skipinv r4, #0x11111111\nlimm.skipinv r5, #0x22222222\nlimm.skipinv r6, #0x33333333\nmov.skipinv.rpt3 r0, r4\nmov.skipinv pa0, r1",
        expected: 0x2222_2222,
    },
    Probe {
        name: "mov.rpt3 r0, r4 as libusc writes it (w1[21] clear): r2",
        code: "limm.skipinv r0, #0xaaaaaaaa\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r2, #0xaaaaaaaa\nlimm.skipinv r4, #0x11111111\nlimm.skipinv r5, #0x22222222\nlimm.skipinv r6, #0x33333333\nmov.skipinv.rpt3 r0, r4\nmov.skipinv pa0, r2",
        expected: 0x3333_3333,
    },
    Probe {
        name: "mov.rpt3 r0, r4 as libGLESv2 writes it (w1[21] set): r0",
        code: "limm.skipinv r0, #0xaaaaaaaa\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r2, #0xaaaaaaaa\nlimm.skipinv r4, #0x11111111\nlimm.skipinv r5, #0x22222222\nlimm.skipinv r6, #0x33333333\n.words 0x20000200, 0x50a12008\nmov.skipinv pa0, r0",
        expected: 0x1111_1111,
    },
    Probe {
        name: "mov.rpt3 r0, r4 as libGLESv2 writes it (w1[21] set): r1",
        code: "limm.skipinv r0, #0xaaaaaaaa\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r2, #0xaaaaaaaa\nlimm.skipinv r4, #0x11111111\nlimm.skipinv r5, #0x22222222\nlimm.skipinv r6, #0x33333333\n.words 0x20000200, 0x50a12008\nmov.skipinv pa0, r1",
        expected: 0x2222_2222,
    },
    Probe {
        name: "mov.rpt3 r0, r4 as libGLESv2 writes it (w1[21] set): r2",
        code: "limm.skipinv r0, #0xaaaaaaaa\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r2, #0xaaaaaaaa\nlimm.skipinv r4, #0x11111111\nlimm.skipinv r5, #0x22222222\nlimm.skipinv r6, #0x33333333\n.words 0x20000200, 0x50a12008\nmov.skipinv pa0, r2",
        expected: 0x3333_3333,
    },
    Probe {
        name: "imae.u32.cout 0xffff * 0xffff + 0xffffffff: the low 32 bits",
        code: "limm.skipinv r4, #0xffff\nlimm.skipinv r6, #0\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r5, #0xffffffff\nimae.skipinv.u32.cout r0, r4.lo, r4.lo, r5\nimae.skipinv.u32.cin r1, r6.lo, r6.lo, #0\nmov.skipinv pa0, r0",
        expected: 0xfffe_0000,
    },
    Probe {
        name: "imae.cout, then imae.cin 0 * 0 + 0: the carry (1)",
        code: "limm.skipinv r4, #0xffff\nlimm.skipinv r6, #0\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r5, #0xffffffff\nimae.skipinv.u32.cout r0, r4.lo, r4.lo, r5\nimae.skipinv.u32.cin r1, r6.lo, r6.lo, #0\nmov.skipinv pa0, r1",
        expected: 0x1,
    },
    Probe {
        name: "imae.cout 0xffff * 0xffff + 1 (no overflow), then .cin: 0",
        code: "limm.skipinv r4, #0xffff\nlimm.skipinv r6, #0\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r5, #0x1\nimae.skipinv.u32.cout r0, r4.lo, r4.lo, r5\nimae.skipinv.u32.cin r1, r6.lo, r6.lo, #0\nmov.skipinv pa0, r1",
        expected: 0x0,
    },
    Probe {
        name: "imae.cout.i1, then imae.cin.i1: the carry through i1 (1)",
        code: "limm.skipinv r4, #0xffff\nlimm.skipinv r6, #0\nlimm.skipinv r1, #0xaaaaaaaa\nlimm.skipinv r5, #0xffffffff\nimae.skipinv.u32.cout.i1 r0, r4.lo, r4.lo, r5\nimae.skipinv.u32.cin.i1 r1, r6.lo, r6.lo, #0\nmov.skipinv pa0, r1",
        expected: 0x1,
    },
    Probe {
        name: "ima16 1 * r2.u8.lo (r2 0xf0e08890): each lane's low byte?",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r1, r2.u8.lo, #0\nmov.skipinv pa0, r0",
        expected: 0x00e0_0090,
    },
    Probe {
        name: "ima16 1 * r2.u8.hi: each lane's high byte?",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r1, r2.u8.hi, #0\nmov.skipinv pa0, r0",
        expected: 0x00f0_0088,
    },
    Probe {
        name: "ima16 1 * r2.s8.lo: sign-extended?",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r1, r2.s8.lo, #0\nmov.skipinv pa0, r0",
        expected: 0xffe0_ff90,
    },
    Probe {
        name: "ima16 1 * r2.o8.lo: the byte - 128?",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r1, r2.o8.lo, #0\nmov.skipinv pa0, r0",
        expected: 0x0060_0010,
    },
    Probe {
        name: "ima16 0 * 0 + r2.u8.hi: c a byte",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r3, #0, r2.u8.hi\nmov.skipinv pa0, r0",
        expected: 0x00f0_0088,
    },
    Probe {
        name: "ima16 1 * #100.u8: an unsigned immediate",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r1, #100.u8, #0\nmov.skipinv pa0, r0",
        expected: 0x0064_0064,
    },
    Probe {
        name: "ima16 1 * #-1.s8: a signed immediate",
        code: "limm.skipinv r1, #0x10001\nlimm.skipinv r2, #0xf0e08890\nlimm.skipinv r3, #0\nlimm.skipinv r0, #0xaaaaaaaa\nima16.skipinv r0, r1, #-1.s8, #0\nmov.skipinv pa0, r0",
        expected: 0xffff_ffff,
    },
    Probe { name: "constants: mov c3 (libusc's table: 1.0)", code: "mov.skipinv pa0, c3", expected: 0x3f80_0000 },
    Probe {
        name: "constants: mov c44: pair 44's first (libusc's flat entry 88)",
        code: "mov.skipinv pa0, c44",
        expected: 0x39a8_3da8,
    },
    Probe { name: "constants: mov c63: pair 63's first", code: "mov.skipinv pa0, c63", expected: 0x7fff_7fff },
    Probe {
        name: "constants: vadd 0, c8: x (pair 8's first, 512.0)",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c8
mov.skipinv pa0, r0",
        expected: 0x4400_0000,
    },
    Probe {
        name: "constants: vadd 0, c8: y (pair 8's second, 1024.0)",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c8
mov.skipinv pa0, r1",
        expected: 0x4480_0000,
    },
    Probe {
        name: "constants: vadd 0, c8.zzzz: 0 (a constant is two wide)",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c8.zzzz
mov.skipinv pa0, r0",
        expected: 0x0000_0000,
    },
    Probe {
        name: "constants: vadd 0, c8.wwww: 0",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c8.wwww
mov.skipinv pa0, r0",
        expected: 0x0000_0000,
    },
    Probe {
        name: "constants: vadd 0, c9: x (pair 9's first, 2048.0)",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c9
mov.skipinv pa0, r0",
        expected: 0x4500_0000,
    },
    Probe {
        name: "constants: vadd 0, c9: y (4096.0)",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c9
mov.skipinv pa0, r1",
        expected: 0x4580_0000,
    },
    Probe {
        name: "vmad r0.wwww, c6, c0: 0 (vmad reads z and w as 0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmad.skipinv r4, r0.wwww, c6, c0
mov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "temporaries: vadd r0.zwzw, 0: x (r2, 3.0, if four wide)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vadd.skipinv r4, r0.zwzw, r6
mov.skipinv pa0, r4",
        expected: 0x4040_0000,
    },
    Probe {
        name: "temporaries: vadd r0.zwzw, 0: y (r3, 4.0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vadd.skipinv r4, r0.zwzw, r6
mov.skipinv pa0, r5",
        expected: 0x4080_0000,
    },
    Probe {
        name: "constants: vmad r0, c6, c0 (1.0 x 32.0 + 0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmad.skipinv r4, r0, c6, c0
mov.skipinv pa0, r4",
        expected: 0x4200_0000,
    },
    Probe {
        name: "constants: vmad r0, r0, c3 (1 x 1 + 1.0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmad.skipinv r4, r0, r0, c3
mov.skipinv pa0, r4",
        expected: 0x4000_0000,
    },
    Probe {
        name: "temporaries: vmad r0.wwww, r0, r6: 0 (z, w read 0 in vmad)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmad.skipinv r4, r0.wwww, r0, r6
mov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "temporaries: vmad r0.zzzz, r0, r6: 0",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmad.skipinv r4, r0.zzzz, r0, r6
mov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "temporaries: vmad r0, r0.wwww, r6: 0 (b's w too)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmad.skipinv r4, r0, r0.wwww, r6
mov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "constants: vadd 0, c8.yyyy (1024.0)",
        code: "limm.skipinv r2, #0
limm.skipinv r3, #0
vadd.skipinv r0, r2, c8.yyyy
mov.skipinv pa0, r0",
        expected: 0x4480_0000,
    },
    Probe {
        name: "constants: vmul c8, 1 (a: 512.0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vmul.skipinv r4, c8, r0.xxxx
mov.skipinv pa0, r4",
        expected: 0x4400_0000,
    },
    Probe {
        name: "vdp r0, r0, r4: x (1, 2, 3, 4 . 16, 32: 80, b reads a pair)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
limm.skipinv r6, #0x42800000
limm.skipinv r7, #0x43000000
vdp.skipinv r0, r0, r4
mov.skipinv pa0, r0",
        expected: 0x42a0_0000,
    },
    Probe {
        name: "vdp r0, r0, r4: y (the same)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
limm.skipinv r6, #0x42800000
limm.skipinv r7, #0x43000000
vdp.skipinv r0, r0, r4
mov.skipinv pa0, r1",
        expected: 0x42a0_0000,
    },
    Probe {
        name: "temporaries: vadd r4, r6, r0.zwzw: 0 (b reads a pair: z, w 0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0
limm.skipinv r7, #0
vadd.skipinv r4, r6, r0.zwzw
mov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "temporaries: vmul r4, r6, r0.wwww: 0 (b, w 0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r6, #0x3f800000
limm.skipinv r7, #0x3f800000
vmul.skipinv r4, r6, r0.wwww
mov.skipinv pa0, r4",
        expected: 0x0000_0000,
    },
    Probe {
        name: "vmad (1 + 2^-12)^2 - 1: 2^-11 + 2^-23 (the product rounded up, then the sum)",
        code: "limm.skipinv r0, #0x3f800800
limm.skipinv r1, #0x3f800800
limm.skipinv r2, #0xbf800000
limm.skipinv r3, #0xbf800000
vmad.skipinv r4, r0, r0, r2
mov.skipinv pa0, r4",
        expected: 0x3a00_0800,
    },
    Probe {
        name: "vdp r0, r0, r4.xyxy: 256 if four lanes, 80 if two",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x40800000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
vdp.skipinv r0, r0, r4.xyxy
mov.skipinv pa0, r0",
        expected: 0x4380_0000,
    },
    Probe {
        name: "vdp r0, r0, r4 with r2 infinite: NaN if a's z is multiplied (by 0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x7f800000
limm.skipinv r3, #0x40800000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
vdp.skipinv r0, r0, r4
mov.skipinv pa0, r0",
        expected: 0x7fff_ffff,
    },
    Probe {
        name: "vmul (1 + 2^-12)^2, a tie: rounded up, 1 + 2^-11 + 2^-23 (not to even)",
        code: "limm.skipinv r0, #0x3f800800
limm.skipinv r1, #0x3f800800
vmul.skipinv r4, r0, r0
mov.skipinv pa0, r4",
        expected: 0x3f80_1001,
    },
    Probe {
        name: "vadd 1 + 2^-24, a tie: 1.0 to even, 1 + 2^-23 up",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x3f800000
limm.skipinv r6, #0x33800000
limm.skipinv r7, #0x33800000
vadd.skipinv r4, r0, r6
mov.skipinv pa0, r4",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "vmad 1 x 1 + 2^-24: the sum's tie",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x3f800000
limm.skipinv r2, #0x33800000
limm.skipinv r3, #0x33800000
vmad.skipinv r4, r0, r0, r2
mov.skipinv pa0, r4",
        expected: 0x3f80_0000,
    },
    Probe {
        name: "vmad (1 + 2^-12)^2 + 0: the product's tie",
        code: "limm.skipinv r0, #0x3f800800
limm.skipinv r1, #0x3f800800
limm.skipinv r2, #0
limm.skipinv r3, #0
vmad.skipinv r4, r0, r0, r2
mov.skipinv pa0, r4",
        expected: 0x3f80_1001,
    },
    Probe {
        name: "vmul (1 + 2^-12)(1 + 2^-13): not a tie (a quarter of an ulp over): to the nearest, 1 + 3 x 2^-13",
        code: "limm.skipinv r0, #0x3f800800
limm.skipinv r1, #0x3f800800
limm.skipinv r6, #0x3f800400
limm.skipinv r7, #0x3f800400
vmul.skipinv r4, r0, r6
mov.skipinv pa0, r4",
        expected: 0x3f80_0c00,
    },    Probe {
        name: "vdp4 i0, r4 (B four registers from the unified store): (1, 2, 3, 0.5).(16, 32, 64, 128) 336",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
limm.skipinv r6, #0x42800000
limm.skipinv r7, #0x43000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x43a8_0000,
    },
    Probe {
        name: "vdp4 i0, -r4: -336",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
limm.skipinv r6, #0x42800000
limm.skipinv r7, #0x43000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, -r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0xc3a8_0000,
    },
    Probe {
        name: "vdp4 rounding: (1 + 2^-12, 1).(1 + 2^-12, -1): exact, 2^-11 + 2^-24 (vmul then vadd: 2^-11 + 2^-23)",
        code: "limm.skipinv r0, #0x3f800800
limm.skipinv r1, #0x3f800000
limm.skipinv r2, #0x00000000
limm.skipinv r3, #0x00000000
limm.skipinv r4, #0x3f800800
limm.skipinv r5, #0xbf800000
limm.skipinv r6, #0x00000000
limm.skipinv r7, #0x00000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x3a00_0400,
    },
    Probe {
        name: "vdp4 order: (2^24, 1, 1, -2^24).1: exact 2 (in order 0, pairs 1)",
        code: "limm.skipinv r0, #0x4b800000
limm.skipinv r1, #0x3f800000
limm.skipinv r2, #0x3f800000
limm.skipinv r3, #0xcb800000
limm.skipinv r4, #0x3f800000
limm.skipinv r5, #0x3f800000
limm.skipinv r6, #0x3f800000
limm.skipinv r7, #0x3f800000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x4000_0000,
    },
    Probe {
        name: "vdp4 zero's sign: (-1, -1, -1, -1).0: four -0 products, -0",
        code: "limm.skipinv r0, #0xbf800000
limm.skipinv r1, #0xbf800000
limm.skipinv r2, #0xbf800000
limm.skipinv r3, #0xbf800000
limm.skipinv r4, #0x00000000
limm.skipinv r5, #0x00000000
limm.skipinv r6, #0x00000000
limm.skipinv r7, #0x00000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x8000_0000,
    },
    Probe {
        name: "vdp3: w left out (a.w infinite): (1, 2, 3).(16, 32, 64) 272",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x7f800000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
limm.skipinv r6, #0x42800000
limm.skipinv r7, #0x00000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp3.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x4388_0000,
    },
    Probe {
        name: "vdp rounding (not paired): (1 + 2^-12, 1).(1 + 2^-12, -1): exact, 2^-11 + 2^-24",
        code: "limm.skipinv r0, #0x3f800800
limm.skipinv r1, #0x3f800000
limm.skipinv r2, #0x00000000
limm.skipinv r3, #0x00000000
limm.skipinv r4, #0x3f800800
limm.skipinv r5, #0xbf800000
limm.skipinv r6, #0x00000000
limm.skipinv r7, #0x00000000
vdp.skipinv r0, r0, r4
mov.skipinv pa0, r0",
        expected: 0x3a00_0400,
    },
    Probe {
        name: "vdp4 rounding a tie: (1, 2^-24).1: up, 1 + 2^-23 (vadd: to even, 1.0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x33800000
limm.skipinv r2, #0x00000000
limm.skipinv r3, #0x00000000
limm.skipinv r4, #0x3f800000
limm.skipinv r5, #0x3f800000
limm.skipinv r6, #0x00000000
limm.skipinv r7, #0x00000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x3f80_0001,
    },
    Probe {
        name: "vdp4 rounding past a tie: (1, 2^-24, 2^-30).1: 1 + 2^-23 if the bits below are kept",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x33800000
limm.skipinv r2, #0x30800000
limm.skipinv r3, #0x00000000
limm.skipinv r4, #0x3f800000
limm.skipinv r5, #0x3f800000
limm.skipinv r6, #0x3f800000
limm.skipinv r7, #0x00000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x3f80_0001,
    },
    Probe {
        name: "vdp4 width: (2^60, 1, -2^60).1: 0, the 1 lost (the sum not exact)",
        code: "limm.skipinv r0, #0x5d800000
limm.skipinv r1, #0x3f800000
limm.skipinv r2, #0xdd800000
limm.skipinv r3, #0x00000000
limm.skipinv r4, #0x3f800000
limm.skipinv r5, #0x3f800000
limm.skipinv r6, #0x3f800000
limm.skipinv r7, #0x00000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r0",
        expected: 0x0000_0000,
    },
    Probe {
        name: "vdp4 r0 in a pair: x only (r1 keeps 2.0)",
        code: "limm.skipinv r0, #0x3f800000
limm.skipinv r1, #0x40000000
limm.skipinv r2, #0x40400000
limm.skipinv r3, #0x3f000000
limm.skipinv r4, #0x41800000
limm.skipinv r5, #0x42000000
limm.skipinv r6, #0x42800000
limm.skipinv r7, #0x43000000
vmov4.skipinv i0, r0 + frcp r2, i1.x
vdp4.skipinv r0, i0, r4 + frcp i1, i2.x
mov.skipinv pa0, r1",
        expected: 0x4000_0000,
    },
];

/// Where probe `k` of a scene is drawn: a cell of a 4 × 4 grid, the triangle's centre.
fn centre(k: usize) -> (u32, u32) {
    (135 + 270 * (k % 4) as u32, 240 + 480 * (k / 4) as u32)
}

/// The pixel each probe is read at: inside its triangle, clear of its edges.
pub fn pixel(k: usize) -> (u32, u32) {
    let (x, y) = centre(k);
    (x, y - 80)
}

/// The triangles of probes `first..first + n` (at most [`PER_SCENE`]), to `f` as meshes.
pub fn with_meshes<R>(first: usize, n: usize, f: impl FnOnce(&[Mesh]) -> R) -> R {
    let zero = Vertex { x: 0.0, y: 0.0, z: 0.5, colour: 0, u: 0.0, v: 0.0 };
    let mut vertices = [[zero; 3]; PER_SCENE];
    for (k, slot) in vertices.iter_mut().enumerate().take(n) {
        let (x, y) = centre(k);
        let (x, y) = (x as f32, y as f32);
        let at = |x, y| Vertex { x, y, ..zero };
        *slot = [at(x - 110.0, y - 150.0), at(x + 110.0, y - 150.0), at(x, y + 150.0)];
    }
    let mesh = |k: usize| Mesh {
        vertices: &vertices[k],
        indices: &[0, 1, 2],
        shading: Shading::Flat,
        viewport: None,
        depth: Depth::OFF,
        transform: None,
        colour: None,
        texture: None,
        modulate: false,
        own: Some(OwnPixel::Probe((first + k) as u8)),
        vertex: None,
        cull: Cull::None,
        layout: None,
        pixel: None,
        buffers: None,
    };
    let mut meshes = [mesh(0); PER_SCENE];
    for (k, slot) in meshes.iter_mut().enumerate().take(n) {
        *slot = mesh(k);
    }
    f(&meshes[..n])
}

/// The packed colour pa0 held, from the framebuffer's pixel: the PBE swaps bytes 0 and 2.
pub fn pa0(pixel: u32) -> u32 {
    (pixel & 0xFF00_FF00) | (pixel >> 16 & 0xFF) | (pixel & 0xFF) << 16
}
