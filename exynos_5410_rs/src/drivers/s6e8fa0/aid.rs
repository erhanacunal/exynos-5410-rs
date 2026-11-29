//! Brightness levels of the S6E8FA0 "I" panel: the gamma, AOR and ELVSS values for each, from
//! the panel's own calibration (MTP), as the vendor kernel computes them.
//!
//! `drivers/video/backlight/dynamic_aid.c` (`dynamic_aid`, the "dynamic AID" algorithm) with the
//! I panel's parameters (`dynamic_aid_s6e8fa0_G.h`, which `s6e8fa0_I_mipi_lcd.c` includes):
//! `init_mtp_data` reads the MTP, `init_gamma_table` packs the result, `init_aid_dimming_table`
//! and `init_elvss_table` give AOR and ELVSS. The integer arithmetic is the kernel's, divisions
//! truncating, so the bytes are the ones the kernel sends.
//!
//! In short: the MTP gives a voltage for each of ten gamma points, VT and gray levels 3 to 255,
//! per colour. They are interpolated to a voltage per gray level. For a level's target
//! luminance (`brightness_base_table`) and gamma curve, each point is matched to the gray level
//! whose luminance on the 300-nit 2.2 curve is closest, and the gamma code is computed back from
//! that gray level's voltage. Up to 105 nit the gamma aims at 110 nit and AOR (the part of each
//! frame the pixels are dark) does the dimming; from 111 to 172 nit both; above, the gamma alone.
//!
//! 300 nit gives the reference gamma for any MTP, which is what SBOOT sends (measured).

/// Gamma points: VT, V3, V11, V23, V35, V51, V87, V151, V203, V255.
const IV: usize = 10;
/// Levels in the kernel's tables, the last one HBM (400 nit, not offered here).
const LEVELS: usize = 55;
/// Levels offered: 10 to 300 nit.
pub const LEVEL_COUNT: usize = LEVELS - 1;
/// `VREG_OUT_X1000` (6.3 V) x 100.
const VREG: i64 = 630_000;
/// `gamma_default_0`: the reference codes per point (VT 0, V3-V203 0x80, V255 0x100).
const GAMMA_DEFAULT: [i64; IV] = [0, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x100];
/// `gamma_formula`: numerator and denominator per point.
const FORMULA: [(i64, i64); IV] = [
    (0, 860),
    (64, 320),
    (64, 320),
    (64, 320),
    (64, 320),
    (64, 320),
    (64, 320),
    (64, 320),
    (64, 320),
    (72, 860),
];
/// `ELVSS_TABLE`, from `ELVSS_STATUS_105` to `_300` (`s6e8fa0_I_param.h`).
const ELVSS: [(u32, u8); 18] = [
    (105, 0x0F),
    (111, 0x0B),
    (119, 0x0A),
    (126, 0x09),
    (134, 0x08),
    (143, 0x07),
    (152, 0x06),
    (162, 0x05),
    (172, 0x05),
    (183, 0x09),
    (195, 0x08),
    (207, 0x07),
    (220, 0x06),
    (234, 0x05),
    (249, 0x04),
    (265, 0x03),
    (282, 0x01),
    (300, 0x00),
];

include!("aid_tables.rs");

/// The panel's calibration: the gamma offsets from its MTP (register `0xC8`) and the ELVSS base
/// (the second parameter of `0xB6`), as the kernel reads them at probe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calibration {
    /// Offset per point (VT to V255) and colour.
    mtp: [[i64; 3]; IV],
    elvss: [u8; 3],
    elvss_base: u8,
}

impl Calibration {
    /// From the 39 MTP bytes and the 3 parameters of `0xB6` read from the panel
    /// (`init_mtp_data`). Read `0xB6` before an ELVSS from [`level`](Self::level) is written
    /// to it, which replaces the base.
    pub fn new(mtp: &[u8; 39], elvss: &[u8; 3]) -> Self {
        let mut offsets = [[0; 3]; IV];
        // V255: a sign byte (bit 0) and a value per colour.
        for c in 0..3 {
            let value = mtp[2 * c + 1] as i64;
            offsets[IV - 1][c] = if mtp[2 * c] & 1 != 0 { -value } else { value };
        }
        // V203 down to VT: sign and magnitude in one byte (bit 7 the sign).
        for (n, iv) in (0..IV - 1).rev().enumerate() {
            for c in 0..3 {
                let byte = mtp[6 + 3 * n + c];
                let value = (byte & 0x7F) as i64;
                offsets[iv][c] = if byte & 0x80 != 0 { -value } else { value };
            }
        }
        Self {
            mtp: offsets,
            elvss: *elvss,
            elvss_base: elvss[1],
        }
    }

    /// The parameters of `0xB6` it was made from; the second is the ELVSS base, added to the
    /// kernel's `ELVSS_TABLE` (measured on a GT-I9500 after SBOOT: 0x0A).
    pub fn elvss(&self) -> [u8; 3] {
        self.elvss
    }

    /// The gamma offsets per point (VT to V255) and colour.
    pub fn offsets(&self) -> [[i64; 3]; IV] {
        self.mtp
    }

    /// The registers for level `level` (0 to [`LEVEL_COUNT`] - 1; see [`nit`]), command bytes
    /// first: gamma (`0xCA`, 34 bytes), AOR (`0xB2`, 8), ELVSS (`0xB6`, 3).
    ///
    /// # Panics
    ///
    /// If `level` is not below [`LEVEL_COUNT`].
    pub fn level(&self, level: usize) -> ([u8; 34], [u8; 8], [u8; 3]) {
        assert!(level < LEVEL_COUNT);
        let codes = self.gamma_codes(level);
        let mut gamma = [0u8; 34];
        gamma[0] = 0xCA;
        for c in 0..3 {
            gamma[1 + 2 * c] = ((codes[IV - 1][c] >> 8) & 1) as u8;
            gamma[2 + 2 * c] = codes[IV - 1][c] as u8;
        }
        for (n, iv) in (0..IV - 1).rev().enumerate() {
            for c in 0..3 {
                gamma[7 + 3 * n + c] = codes[iv][c] as u8;
            }
        }
        let [p1, p6, p7] = AOR[level];
        let aor = [0xB2, p1, 0, 0, 0, 0, p6, p7];
        let nit = LEVEL_NIT[level];
        let step = ELVSS
            .iter()
            .find(|&&(top, _)| nit <= top)
            .map_or(0, |&(_, v)| v);
        let elvss = [0xB6, 0x2C, self.elvss_base.wrapping_add(step)];
        (gamma, aor, elvss)
    }

    /// `calc_point_voltages`: the voltage of each point and colour, x 1e5.
    #[allow(clippy::needless_range_loop)] // indexed as the kernel's loops, for comparison
    fn point_voltages(&self) -> [[i64; 3]; IV] {
        let mut p = [[0i64; 3]; IV];
        for c in 0..3 {
            let index =
                (GAMMA_DEFAULT[0] + self.mtp[0][c]).clamp(0, VT_VOLTAGE.len() as i64 - 1) as usize;
            p[0][c] = VREG - VREG * VT_VOLTAGE[index] / FORMULA[0].1;
        }
        for iv in (1..IV).rev() {
            let (numerator, denominator) = FORMULA[iv];
            for c in 0..3 {
                let (t1, t2) = if iv == 1 {
                    (VREG, VREG - p[2][c])
                } else if iv == IV - 1 {
                    (VREG, VREG)
                } else {
                    (p[0][c], p[0][c] - p[iv + 1][c])
                };
                p[iv][c] =
                    t1 - t2 * (GAMMA_DEFAULT[iv] + self.mtp[iv][c] + numerator) / denominator;
            }
        }
        p
    }

    /// `calc_output_voltages`: the voltage of every gray level, between the points.
    fn output_voltages(p: &[[i64; 3]; IV]) -> [[i64; 3]; 256] {
        let mut o = [[0i64; 3]; 256];
        for iv in (1..IV).rev() {
            let count = (IV_GRAY[iv] - IV_GRAY[iv - 1]) as i64;
            for c in 0..3 {
                let diff = if iv == 1 {
                    VREG - p[1][c]
                } else {
                    p[iv - 1][c] - p[iv][c]
                };
                for i in 0..count {
                    o[IV_GRAY[iv] - i as usize][c] = p[iv][c] + diff * i / count;
                }
            }
        }
        o[0] = [VREG; 3];
        o
    }

    /// `min_diff_gray`: the gray level whose luminance on the lookup curve is nearest `value`,
    /// scanning up to the first interval that holds it (the later one on a tie).
    fn nearest_gray(value: i64) -> usize {
        let lut = |i: usize| (300 * CURVE_2P20[i] + 50) / 100;
        let mut best = 0;
        let mut min = lut(255) + 1;
        for i in 0..256 {
            let diff = (lut(i) - value).abs();
            if diff <= min {
                min = diff;
                best = i;
            }
            if i > 0 && lut(i - 1) <= value && value <= lut(i) {
                break;
            }
        }
        best
    }

    /// `calc_l_values` to `calc_gamma`: the codes per point and colour for `level`.
    fn gamma_codes(&self, level: usize) -> [[i64; 3]; IV] {
        let p = self.point_voltages();
        let o = Self::output_voltages(&p);
        let base = BRIGHTNESS_BASE[level];
        let curve = &CURVE_POINTS[LEVEL_CURVE[level] as usize];
        let mut m = [[0i64; 3]; IV];
        for iv in 1..IV {
            let luminance = if iv == IV - 1 {
                base * 10_000
            } else {
                (base * curve[iv] + 50) / 100
            };
            let gray = (Self::nearest_gray(luminance) as i64 + OFFSET_GRAY[level][iv] as i64)
                .clamp(0, 255);
            m[iv] = o[gray as usize];
        }
        m[0] = p[0];
        let mut codes = [[0i64; 3]; IV];
        for iv in 1..IV {
            let (numerator, denominator) = FORMULA[iv];
            for c in 0..3 {
                let (t1, t2) = if iv == 1 {
                    (VREG - m[1][c], VREG - m[2][c])
                } else if iv == IV - 1 {
                    (VREG - m[iv][c], VREG)
                } else {
                    (m[0][c] - m[iv][c], m[0][c] - m[iv + 1][c])
                };
                codes[iv][c] = (t1 + 1) * denominator / if t2 == 0 { 1 } else { t2 }
                    - numerator
                    - self.mtp[iv][c]
                    + OFFSET_COLOR[level][3 * iv + c] as i64;
            }
        }
        codes[0] = [GAMMA_DEFAULT[0]; 3];
        codes
    }
}

/// The luminance of level `level`, in nit (`candela_table`).
///
/// # Panics
///
/// If `level` is not below [`LEVEL_COUNT`].
pub fn nit(level: usize) -> u32 {
    assert!(level < LEVEL_COUNT);
    LEVEL_NIT[level]
}

/// The level for a backlight brightness of 0 to 255, as `get_backlight_level_from_brightness`:
/// the brightest level not above `brightness` nit, at least 10 nit, and 249 to 255 mapped to
/// 249, 265, 282 and 300 nit as the kernel does.
pub fn level_for_brightness(brightness: u8) -> usize {
    let nit = match brightness {
        250..=251 => 265,
        252..=253 => 282,
        254..=255 => 300,
        b => b as u32,
    };
    LEVEL_NIT[..LEVEL_COUNT]
        .iter()
        .rposition(|&n| n <= nit)
        .unwrap_or(0)
}
