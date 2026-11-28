//! The GT-I9500's panel, a Samsung S6E8FA0 AMOLED (the "I" variant: `lcdtype=4227143`, ID 7):
//! reset and the command sequences that turn it on and off.
//!
//! From the vendor kernel's `drivers/video/backlight/s6e8fa0_I_mipi_lcd.c` (`reset_lcd` in
//! `mach-exynos/board-universal5410-display.c`, `s6e8fa0_ldi_init`, `_ldi_enable`,
//! `_ldi_disable`) and `s6e8fa0_I_param.h`. The sequences are sent as the kernel sends them,
//! trailing zero bytes included.
//!
//! Not done yet: the kernel's brightness setup (`update_brightness`: gamma from the panel's
//! MTP data, AID, ELVSS, ACL), which needs reads from the panel. Until then the panel runs
//! with the gamma it loads at reset.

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
    0xBC, 0x20, 0x38, 0x64, 0x64, 0x00, 0x03, 0xE8, 0x00, 0x00, 0xB2, 0xC2, 0xC2, 0xAC, 0xAE, 0xC1, 0xB5, 0x00, 0x78, 0xB1,
    0x6C, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB8, 0xB8, 0xA8, 0x90, 0x90, 0xA8, 0xA0, 0x00, 0x88, 0x90, 0x90, 0x08, 0x00, 0x00,
    0x00, 0x00, 0x55, 0x55, 0x55, 0x5A, 0x3A, 0x28, 0x28, 0x2A, 0x48, 0x24, 0x2A, 0x05, 0x05, 0x05, 0x05, 0x05, 0x04,
];
const TOUCHKEY_ON: &[u8] = &[0xFF, 0x07, 0x01];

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

/// `s6e8fa0_ldi_init` without `update_brightness`, then `s6e8fa0_ldi_enable`: sleep out,
/// LTPS timing, gamma update, PSRE off, touch keys' light on, display on.
pub fn power_on(dsim: &Dsim) -> Result<(), dsim::Error> {
    let mct = Mct::new();
    dsim.dcs_write(TEST_KEY_ON_F0)?;
    dsim.dcs_write(SLEEP_OUT)?;
    mct.delay_ms(22);
    for seq in [LTPS_F2, LTPS_GLOBAL_3RD, LTPS_CB_3RD, LTPS_GLOBAL_33RD, LTPS_CB_33RD, GAMMA_UPDATE] {
        dsim.dcs_write(seq)?;
    }
    mct.delay_ms(100);
    for seq in [PSRE_MODE_OFF, PSRE_MODE_SET2, PSRE_MODE_SET3] {
        dsim.dcs_write(seq)?;
    }
    for seq in [TEST_KEY_ON_FC, TOUCHKEY_ON, TEST_KEY_OFF_FC, DISPLAY_ON] {
        dsim.dcs_write(seq)?;
    }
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
