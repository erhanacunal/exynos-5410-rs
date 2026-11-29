//! The GT-I9500's panel, a Samsung S6E8FA0 AMOLED (the "I" variant: `lcdtype=4227143`, ID 7):
//! reset and the command sequences that turn it on and off.
//!
//! From the vendor kernel's `drivers/video/backlight/s6e8fa0_I_mipi_lcd.c` (`reset_lcd` in
//! `mach-exynos/board-universal5410-display.c`, `s6e8fa0_ldi_init`, `_ldi_enable`,
//! `_ldi_disable`) and `s6e8fa0_I_param.h`. The sequences are sent as the kernel sends them,
//! trailing zero bytes included.
//!
//! [`reset`] must happen with the DSI clock lane in LP-11, not with the continuous HS clock
//! running (measured: the panel then misses the start of every HS packet after sleep out and
//! stays dark); [`Dsim::init`] does so.
//!
//! Brightness: the panel keeps its brightness registers until it is reset; sleep out and
//! display on alone light it after a reset (measured). [`Brightness::level`] gives the
//! registers of one of the kernel's 54 levels, 10 to 300 nit, computed from the panel's own
//! calibration ([`read_calibration`], [`aid`]) as the kernel does; [`Brightness::read`] takes
//! the values the panel has now; [`Brightness::DEFAULT`] is the kernel's reference
//! (`gamma_default`, the 300-nit table of every panel).

pub mod aid;

use crate::drivers::dsim::{self, Dsim};
use crate::drivers::gpio;
use crate::drivers::mct::Mct;

const TEST_KEY_ON_F0: &[u8] = &[0xF0, 0x5A, 0x5A];
const TEST_KEY_ON_FC: &[u8] = &[0xFC, 0x5A, 0x5A];
const TEST_KEY_OFF_FC: &[u8] = &[0xFC, 0xA5, 0xA5];
const SLEEP_OUT: &[u8] = &[0x11, 0x00, 0x00];
const SLEEP_IN: &[u8] = &[0x10, 0x00, 0x00];
const DISPLAY_ON: &[u8] = &[0x29, 0x00, 0x00];
const DISPLAY_OFF: &[u8] = &[0x28, 0x00, 0x00];
const LTPS_F2: &[u8] = &[0xF2, 0x00, 0x04, 0x0C];
const LTPS_GLOBAL_3RD: &[u8] = &[0xB0, 0x02, 0x00];
const LTPS_CB_3RD: &[u8] = &[0xCB, 0x10, 0x10];
const LTPS_GLOBAL_33RD: &[u8] = &[0xB0, 0x20, 0x00];
const LTPS_CB_33RD: &[u8] = &[0xCB, 0x02, 0x00];
const GAMMA_UPDATE: &[u8] = &[0xF7, 0x03, 0x00];
const PSRE_MODE_OFF: &[u8] = &[0xB5, 0x03, 0x99, 0x35];
const PSRE_MODE_SET2: &[u8] = &[0xE3, 0xFF, 0xFF, 0xFF, 0xFF];
const PSRE_MODE_SET3: &[u8] = &[
    0xBC, 0x20, 0x38, 0x64, 0x64, 0x00, 0x03, 0xE8, 0x00, 0x00, 0xB2, 0xC2, 0xC2, 0xAC, 0xAE, 0xC1,
    0xB5, 0x00, 0x78, 0xB1, 0x6C, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB8, 0xB8, 0xA8, 0x90, 0x90, 0xA8,
    0xA0, 0x00, 0x88, 0x90, 0x90, 0x08, 0x00, 0x00, 0x00, 0x00, 0x55, 0x55, 0x55, 0x5A, 0x3A, 0x28,
    0x28, 0x2A, 0x48, 0x24, 0x2A, 0x05, 0x05, 0x05, 0x05, 0x05, 0x04,
];
const TOUCHKEY_ON: &[u8] = &[0xFF, 0x07, 0x01];

/// The panel's ID register (`LDI_ID_REG`), 3 bytes.
pub const REG_ID: u8 = 0x04;
/// MTP calibration (`LDI_MTP_REG`), 39 bytes with the HBM values.
pub const REG_MTP: u8 = 0xC8;
/// Gamma table, 33 parameters.
pub const REG_GAMMA: u8 = 0xCA;
/// AOR (AID) control, 7 parameters.
pub const REG_AOR: u8 = 0xB2;
/// ELVSS, 2 parameters.
pub const REG_ELVSS: u8 = 0xB6;

const ACL_OFF: &[u8] = &[0x55, 0x00, 0x00];

/// The brightness registers: gamma (`0xCA`), AOR (`0xB2`), ELVSS (`0xB6`), command byte first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Brightness {
    /// `0xCA` and its 33 parameters: V255 R, G, B as 9-bit values in two bytes each, then
    /// V203 down to V3 and VT, one byte per colour (`init_gamma_table`).
    pub gamma: [u8; 34],
    /// `0xB2` and 7 parameters.
    pub aor: [u8; 8],
    /// `0xB6` and 2 parameters.
    pub elvss: [u8; 3],
}

impl Brightness {
    /// The kernel's reference gamma (`gamma_default_0`: V255 0x100, V203-V3 0x80, VT 0),
    /// `SEQ_AOR_CONTROL` and `SEQ_ELVSS_CONDITION_SET`.
    pub const DEFAULT: Self = Self {
        gamma: [
            0xCA, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
            0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
            0x80, 0x80, 0x80, 0x00, 0x00, 0x00,
        ],
        aor: [0xB2, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06],
        elvss: [0xB6, 0x2C, 0x00],
    };

    /// Reads the registers from the panel as they are now: as the bootloader set them, before
    /// any reset.
    pub fn read(dsim: &Dsim) -> Result<Self, dsim::Error> {
        let mut value = Self::DEFAULT;
        dsim.dcs_read(REG_GAMMA, &mut value.gamma[1..])?;
        dsim.dcs_read(REG_AOR, &mut value.aor[1..])?;
        dsim.dcs_read(REG_ELVSS, &mut value.elvss[1..])?;
        Ok(value)
    }

    /// Level `level` of [`aid`] (0 to [`aid::LEVEL_COUNT`] - 1, 10 to 300 nit) for this panel.
    pub fn level(calibration: &aid::Calibration, level: usize) -> Self {
        let (gamma, aor, elvss) = calibration.level(level);
        Self { gamma, aor, elvss }
    }

    /// Sends them as `update_brightness` does: gamma, AOR, gamma update, ACL off, ELVSS.
    pub fn write(&self, dsim: &Dsim) -> Result<(), dsim::Error> {
        dsim.dcs_write(&self.gamma)?;
        dsim.dcs_write(&self.aor)?;
        dsim.dcs_write(GAMMA_UPDATE)?;
        dsim.dcs_write(ACL_OFF)?;
        dsim.dcs_write(&self.elvss)?;
        Ok(())
    }
}

/// Reads the panel's calibration: the MTP (`0xC8`) and the ELVSS base (`0xB6`), as the kernel
/// does at probe. Read it before writing a level, which replaces the ELVSS base.
pub fn read_calibration(dsim: &Dsim) -> Result<aid::Calibration, dsim::Error> {
    let mut mtp = [0u8; 39];
    dsim.dcs_read(REG_MTP, &mut mtp)?;
    let mut elvss = [0u8; 3];
    dsim.dcs_read(REG_ELVSS, &mut elvss)?;
    Ok(aid::Calibration::new(&mtp, &elvss))
}

/// Pulses the panel's reset, `GPIO_MLCD_RST` = GPJ1(0), as `reset_lcd`: high 5 ms, low 5 ms,
/// high, then 12 ms.
pub fn reset() {
    let mct = Mct::new();
    let pin = gpio::GPJ1.pin(0);
    pin.set_output(true);
    mct.delay_us(5_000);
    pin.write(false);
    mct.delay_us(5_000);
    pin.write(true);
    mct.delay_us(12_000);
}

/// `s6e8fa0_ldi_init`, then `s6e8fa0_ldi_enable`: sleep out, LTPS timing, gamma update, PSRE
/// off, the brightness registers if given (`update_brightness`), touch keys' light on,
/// display on.
pub fn power_on(dsim: &Dsim, brightness: Option<&Brightness>) -> Result<(), dsim::Error> {
    let mct = Mct::new();
    dsim.dcs_write(TEST_KEY_ON_F0)?;
    dsim.dcs_write(SLEEP_OUT)?;
    mct.delay_ms(22);
    for seq in [
        LTPS_F2,
        LTPS_GLOBAL_3RD,
        LTPS_CB_3RD,
        LTPS_GLOBAL_33RD,
        LTPS_CB_33RD,
        GAMMA_UPDATE,
    ] {
        dsim.dcs_write(seq)?;
    }
    mct.delay_ms(100);
    for seq in [PSRE_MODE_OFF, PSRE_MODE_SET2, PSRE_MODE_SET3] {
        dsim.dcs_write(seq)?;
    }
    if let Some(brightness) = brightness {
        brightness.write(dsim)?;
    }
    for seq in [TEST_KEY_ON_FC, TOUCHKEY_ON, TEST_KEY_OFF_FC, DISPLAY_ON] {
        dsim.dcs_write(seq)?;
    }
    Ok(())
}

/// The panel's DCS power mode (`get_power_mode`, 0x0A): bit 7 booster on, bit 4 sleep out,
/// bit 3 normal mode, bit 2 display on.
pub fn power_mode(dsim: &Dsim) -> Result<u8, dsim::Error> {
    let mut value = [0];
    dsim.dcs_read_standard(0x0A, &mut value)?;
    Ok(value[0])
}

/// The least the DCS standard asks for: sleep out, 120 ms, display on (the test key first, as
/// the panel driver sends it).
pub fn minimal_on(dsim: &Dsim) -> Result<(), dsim::Error> {
    let mct = Mct::new();
    dsim.dcs_write(TEST_KEY_ON_F0)?;
    dsim.dcs_write(SLEEP_OUT)?;
    mct.delay_ms(120);
    dsim.dcs_write(DISPLAY_ON)?;
    Ok(())
}

/// `s6e8fa0_ldi_disable`: display off, 35 ms, sleep in, 125 ms.
pub fn power_off(dsim: &Dsim) -> Result<(), dsim::Error> {
    let mct = Mct::new();
    dsim.dcs_write(DISPLAY_OFF)?;
    mct.delay_ms(35);
    dsim.dcs_write(SLEEP_IN)?;
    mct.delay_ms(125);
    Ok(())
}
