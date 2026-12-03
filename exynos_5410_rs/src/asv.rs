//! Adaptive supply voltage (ASV): the voltage this particular chip needs for each rate of the
//! A15 and the A7 cluster and of the GPU, from what the factory fused into the chip ID block.
//!
//! From the vendor kernel's `mach-exynos/asv-exynos5410.c` and its tables
//! (`mach/asv-exynos5410.h` `arm_asv_volt_info`, `kfc_asv_volt_info`, `g3d_asv_volt_info`).
//! All three take the same group (`exynos5410_get_asv_group_kfc` and `_g3d` are `_arm`'s
//! twins), each with its own offsets. The fuses give either a speed group
//! (`CHIP_ID3[3]` set: group A ± B, plus voltage offsets in `CHIP_ID4`), or a leakage current
//! (IDS, `CHIP_ID3[31:24]`) and a speed monitor reading (HPM, `CHIP_ID4[6:0]`) mapped to a
//! group by `refer_table_get_asv`. Three lots, and chips with no HPM value, take group 0, the
//! highest voltages. The kernel uses this table from chip revision 1.0 on.

use crate::{mmio, soc};

const CHIP_ID3: usize = soc::CHIPID_BASE + 0x04;
const LOT_ID: usize = soc::CHIPID_BASE + 0x14;
const CHIP_ID4: usize = soc::CHIPID_BASE + 0x1C;
/// `EXYNOS5_CLKGATE_IP_PERIS` bit 0, `chipid_apbif`.
const CLKGATE_IP_PERIS: usize = soc::CMU_BASE + 0x1_0960;

/// `special_lot_list`: lots that take group 0.
const SPECIAL_LOTS: [&[u8; 5]; 3] = [b"NZXK8", b"NZXKR", b"NZXT6"];
/// `refer_table_get_asv`: the highest IDS and HPM of each group, with
/// `refer_use_table_get_asv`'s unused entries as `None`.
const IDS_LIMITS: [Option<u32>; 13] = [
    None,
    Some(9),
    Some(13),
    Some(17),
    Some(22),
    Some(29),
    Some(37),
    Some(47),
    Some(58),
    Some(72),
    Some(87),
    Some(100),
    Some(999),
];
const HPM_LIMITS: [Option<u32>; 13] = [
    None,
    None,
    Some(40),
    Some(43),
    Some(46),
    Some(49),
    Some(52),
    Some(55),
    Some(58),
    Some(60),
    Some(999),
    None,
    Some(999),
];

/// `arm_asv_volt_info` from 1600 MHz down: the rate in MHz, then µV for groups 0 to 12.
const ARM_VOLTS: [(u32, [u32; 13]); 15] = [
    (
        1600,
        [
            1200000, 1187500, 1175000, 1162500, 1150000, 1162500, 1150000, 1137500, 1125000, 1100000, 1075000, 1075000,
            1062500,
        ],
    ),
    (
        1500,
        [
            1175000, 1162500, 1150000, 1137500, 1125000, 1137500, 1125000, 1112500, 1100000, 1075000, 1050000, 1050000,
            1037500,
        ],
    ),
    (
        1400,
        [
            1137500, 1125000, 1112500, 1100000, 1087500, 1100000, 1087500, 1075000, 1062500, 1037500, 1012500, 1012500,
            1000000,
        ],
    ),
    (
        1300,
        [
            1100000, 1087500, 1075000, 1062500, 1050000, 1062500, 1050000, 1037500, 1025000, 1000000, 975000, 975000,
            975000,
        ],
    ),
    (
        1200,
        [
            1062500, 1050000, 1037500, 1025000, 1012500, 1025000, 1012500, 1000000, 987500, 975000, 962500, 962500,
            950000,
        ],
    ),
    (
        1100,
        [1037500, 1025000, 1012500, 1000000, 987500, 1000000, 987500, 975000, 962500, 950000, 937500, 937500, 925000],
    ),
    (1000, [1000000, 987500, 975000, 962500, 950000, 962500, 950000, 937500, 937500, 925000, 925000, 925000, 912500]),
    (900, [962500, 950000, 937500, 925000, 912500, 925000, 912500, 912500, 912500, 912500, 912500, 912500, 912500]),
    (800, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (700, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (600, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (500, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (400, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (300, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (200, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
];
/// `kfc_asv_volt_info` from 1300 MHz down: the rate in MHz, then µV for groups 0 to 12.
const KFC_VOLTS: [(u32, [u32; 13]); 12] = [
    (
        1300,
        [
            1312500, 1287500, 1262500, 1250000, 1237500, 1225000, 1212500, 1200000, 1187500, 1175000, 1175000, 1175000,
            1175000,
        ],
    ),
    (
        1200,
        [
            1312500, 1287500, 1262500, 1250000, 1237500, 1225000, 1212500, 1200000, 1187500, 1175000, 1175000, 1175000,
            1175000,
        ],
    ),
    (
        1100,
        [
            1250000, 1225000, 1200000, 1187500, 1175000, 1162500, 1150000, 1137500, 1125000, 1112500, 1112500, 1112500,
            1112500,
        ],
    ),
    (
        1000,
        [
            1187500, 1162500, 1137500, 1125000, 1112500, 1100000, 1087500, 1075000, 1062500, 1050000, 1050000, 1050000,
            1050000,
        ],
    ),
    (
        900,
        [
            1125000, 1100000, 1075000, 1062500, 1050000, 1037500, 1025000, 1012500, 1000000, 987500, 987500, 987500,
            987500,
        ],
    ),
    (
        800,
        [1075000, 1050000, 1025000, 1012500, 1000000, 987500, 975000, 962500, 950000, 950000, 950000, 950000, 950000],
    ),
    (700, [1025000, 1000000, 975000, 962500, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000]),
    (600, [975000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000]),
    (500, [950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000]),
    (400, [950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000]),
    (300, [950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000]),
    (200, [950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000, 950000]),
];
/// `g3d_asv_volt_info`: the GPU's (`vdd_g3d`) voltage for each rate, in µV, by group.
const G3D_VOLTS: [(u32, [u32; 13]); 6] = [
    (532, [1150000, 1137500, 1125000, 1100000, 1087500, 1075000, 1062500, 1050000, 1037500, 1025000, 1012500, 1000000, 1000000]),
    (480, [1100000, 1087500, 1075000, 1062500, 1050000, 1037500, 1025000, 1012500, 1000000, 987500, 975000, 962500, 950000]),
    (350, [987500, 975000, 962500, 950000, 937500, 925000, 925000, 912500, 912500, 900000, 900000, 900000, 900000]),
    (266, [950000, 937500, 925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (177, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
    (89, [925000, 912500, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000, 900000]),
];
/// `BASE_VOLTAGE_OFFSET`: above it a speed group's "up" offset applies, at or below the "down".
const OFFSET_SPLIT_UV: u32 = 1_000_000;

/// What the fuses say, and the group the kernel would pick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Asv {
    /// `CHIP_ID3` as read.
    pub chip_id3: u32,
    /// `CHIP_ID4` as read.
    pub chip_id4: u32,
    /// The lot name, as `exynos5410_check_lot_id` decodes it.
    pub lot: [u8; 5],
    /// The leakage current fuse (IDS), 0 when a speed group is fused.
    pub ids: u32,
    /// The speed monitor fuse (HPM, "TMCB"), 0 when a speed group is fused.
    pub hpm: u32,
    /// Whether a speed group is fused (`is_speedgroup`).
    pub speed_group: bool,
    /// Whether the lot is special, or HPM is 0: group 0 (or the speed group).
    pub special: bool,
    /// The group, 0 to 12.
    pub group: usize,
    /// The A15's voltage offsets above and at or below 1 V, in 25 mV steps (speed groups only).
    pub arm_offsets: [u32; 2],
    /// The A7's, likewise (`CHIP_ID4[13:12]` and `[15:14]`).
    pub kfc_offsets: [u32; 2],
    /// The GPU's, likewise (`CHIP_ID4[25:24]` and `[27:26]`).
    pub g3d_offsets: [u32; 2],
}

impl Asv {
    /// Reads the fuses and picks the group as `exynos5410_init_asv` and
    /// `exynos5410_get_asv_group_arm` do.
    pub fn read() -> Self {
        if mmio::read(CLKGATE_IP_PERIS) & 1 == 0 {
            mmio::modify(CLKGATE_IP_PERIS, 0, 1);
        }
        let chip_id3 = mmio::read(CHIP_ID3);
        let chip_id4 = mmio::read(CHIP_ID4);
        let lot = lot_name(mmio::read(LOT_ID));
        let mut special = SPECIAL_LOTS.iter().any(|name| **name == lot);
        let speed_group = !special && chip_id3 & (1 << 3) != 0;
        let (mut ids, mut hpm, mut special_group) = (0, 0, 0);
        if speed_group {
            let a = (chip_id3 >> 17) & 0xF;
            let b = (chip_id3 >> 21) & 0x3;
            special_group = if chip_id3 & (1 << 23) == 0 { a.saturating_sub(b) } else { a + b };
        } else if !special {
            ids = (chip_id3 >> 24) & 0xFF;
            hpm = chip_id4 & 0x7F;
        }
        if hpm == 0 {
            // As the kernel: also with a speed group fused, whose HPM it never reads.
            special = true;
        }
        let group = if special {
            special_group as usize
        } else {
            (0..IDS_LIMITS.len())
                .find(|&i| {
                    IDS_LIMITS[i].is_some_and(|limit| ids <= limit) || HPM_LIMITS[i].is_some_and(|limit| hpm <= limit)
                })
                .unwrap_or(0)
        };
        let arm_offsets = [(chip_id4 >> 8) & 3, (chip_id4 >> 10) & 3];
        let kfc_offsets = [(chip_id4 >> 12) & 3, (chip_id4 >> 14) & 3];
        let g3d_offsets = [(chip_id4 >> 24) & 3, (chip_id4 >> 26) & 3];
        Self {
            chip_id3,
            chip_id4,
            lot,
            ids,
            hpm,
            speed_group,
            special,
            group: group.min(12),
            arm_offsets,
            kfc_offsets,
            g3d_offsets,
        }
    }

    /// The A15's voltage for `mhz` in µV (`get_match_volt(ID_ARM, ...)`), with the speed
    /// group's offset; `None` for a rate not in the table.
    pub fn arm_microvolts(&self, mhz: u32) -> Option<u32> {
        self.microvolts(&ARM_VOLTS, self.arm_offsets, mhz)
    }

    /// The A7's voltage for `mhz` in µV (`get_match_volt(ID_KFC, ...)`), with the speed group's
    /// offset; `None` for a rate not in the table.
    pub fn kfc_microvolts(&self, mhz: u32) -> Option<u32> {
        self.microvolts(&KFC_VOLTS, self.kfc_offsets, mhz)
    }

    /// The GPU's voltage for `mhz` in µV (`get_match_volt(ID_G3D, ...)`), with the speed
    /// group's offset; `None` for a rate not in the table.
    pub fn g3d_microvolts(&self, mhz: u32) -> Option<u32> {
        self.microvolts(&G3D_VOLTS, self.g3d_offsets, mhz)
    }

    /// `exynos5410_apply_volt_offset` on `table`'s entry for `mhz`.
    fn microvolts(&self, table: &[(u32, [u32; 13])], offsets: [u32; 2], mhz: u32) -> Option<u32> {
        let volts = table.iter().find(|(rate, _)| *rate == mhz)?.1[self.group];
        if !self.speed_group {
            return Some(volts);
        }
        let offset = if volts > OFFSET_SPLIT_UV { offsets[0] } else { offsets[1] };
        Some(volts + 25_000 * offset)
    }
}

/// `exynos5410_check_lot_id`: the register's bits reversed, bits 11-31 of that as four base-36
/// digits after an `N`.
fn lot_name(raw: u32) -> [u8; 5] {
    let mut value = (raw.reverse_bits() >> 11) & 0x1F_FFFF;
    let mut name = *b"N0000";
    for slot in name[1..].iter_mut().rev() {
        let digit = (value % 36) as u8;
        value /= 36;
        *slot = if digit < 10 { b'0' + digit } else { b'A' + digit - 10 };
    }
    name
}
