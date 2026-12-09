//! GPIO pins of the Samsung 4-bit banks: `CON` (4 bits per pin), `DAT`, `PUD` (2 bits per pin),
//! `DRV`, at +0x0, +0x4, +0x8, +0xC of each bank (vendor kernel `plat-samsung`, `gpio-cfg`).
//!
//! Only the GPX banks, the always-on wake-up banks with the phone's keys, are named here
//! ([`GPX0`]..[`GPX3`]); [`Bank::at`] reaches any other one by its address.

use crate::{mmio, soc};

/// One bank of up to eight pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bank {
    base: usize,
}

/// GPX0..GPX3: `drivers/gpio/gpio-samsung.c:3865-3872`, from 0x13400C00, 0x20 apart.
pub const GPX0: Bank = Bank::at(soc::GPX0_BASE);
/// See [`GPX0`].
pub const GPX1: Bank = Bank::at(soc::GPX0_BASE + 0x20);
/// See [`GPX0`].
pub const GPX2: Bank = Bank::at(soc::GPX0_BASE + 0x40);
/// See [`GPX0`].
pub const GPX3: Bank = Bank::at(soc::GPX0_BASE + 0x60);

/// GPA0, the first bank of the "right top" block: UART1 on pins 4-7 (RXD, TXD, CTS, RTS,
/// function 2), the GPS chip's line (`gpio-exynos5410-3g-rev00.h:20-27`).
pub const GPA0: Bank = Bank::at(soc::GPIO_RT_BASE);
/// GPA2, in the "right top" block at +0x40: HS-I2C1's SDA and SCL on pins 2 and 3, the PMIC's
/// bus (`GPIO_AP_PMIC_SDA`/`SCL`, `mach-exynos/include/mach/gpio-exynos5410-3g-rev00.h:35`;
/// function 3, `mach-exynos/setup-hs-i2c1.c`). Bank offsets: the order of
/// `exynos5410_gpios_RT` in `drivers/gpio/gpio-samsung.c`, 0x20 apart.
pub const GPA2: Bank = Bank::at(soc::GPIO_RT_BASE + 0x40);
/// GPZ, the audio block's only bank (`exynos5410_gpios_AUDIO`), in the audio power domain
/// (`audss`): I2S0's pins, BCLK 0, CDCLK 1, LRCLK 2, data in 3, data out 4-6 (function 2,
/// `dev-audio.c` `exynos5_cfg_i2s`).
pub const GPZ: Bank = Bank::at(soc::GPIO_AUDIO_BASE);
/// GPB1, "right top" +0x80: SPI2, the audio codec's bus, clock on pin 1, chip select pin 2,
/// data pins 3 and 4 (function 5, `mach-exynos/setup-spi.c` `s3c64xx_spi2_cfg_gpio`).
pub const GPB1: Bank = Bank::at(soc::GPIO_RT_BASE + 0x80);
/// GPB2, "right top" +0xA0: pin 0 is PWM timer 0's output TOUT0 (function 2), the vibration
/// motor's PWM (`GPIO_VIBTONE_PWM`, `gpio-exynos5410-3g-rev00.h:44`).
pub const GPB2: Bank = Bank::at(soc::GPIO_RT_BASE + 0xA0);
/// GPB3, "right top" +0xC0: I2C0, the touch screen's bus, on pins 0 (SDA) and 1 (SCL)
/// (`GPIO_TSP_SDA_18V`/`SCL`, `gpio-exynos5410-3g-rev00.h:48`).
pub const GPB3: Bank = Bank::at(soc::GPIO_RT_BASE + 0xC0);
/// GPC1, "right top" +0x120 (after GPC0 and GPC3): the WiFi chip's SDIO bus on DW MMC channel 1,
/// clock pin 0, command pin 1, data pins 3-6 (`GPIO_WLAN_SDIO_*`, function 2,
/// `gpio-exynos5410-3g-rev00.h:63-74`).
pub const GPC1: Bank = Bank::at(soc::GPIO_RT_BASE + 0x120);
/// GPD1, "right top" +0x180 (after GPC2 and GPM5): pin 1 is set to function 2 for DW MMC
/// channel 1 by the kernel's `exynos_dwmci1_cfg_gpio`, pins 4-7 are its data lines 4-7.
pub const GPD1: Bank = Bank::at(soc::GPIO_RT_BASE + 0x180);
/// GPF1, "right top" +0x200: pin 6 enables the panel's MIPI 1.8 V (`GPIO_MIPI_18V_EN`).
pub const GPF1: Bank = Bank::at(soc::GPIO_RT_BASE + 0x200);
/// GPG0, "right top" +0x220: pin 6 is `GPIO_OLED_ID`.
pub const GPG0: Bank = Bank::at(soc::GPIO_RT_BASE + 0x220);
/// GPH1, "right top" +0x2A0: pin 3 is the touch keys' interrupt (`GPIO_2_TOUCH_INT`).
pub const GPH1: Bank = Bank::at(soc::GPIO_RT_BASE + 0x2A0);
/// GPK0, "left bottom" +0xA0: the touch keys' bit-banged bus, clock on pin 6 and data on pin 7
/// (`GPIO_2_TOUCH_SCL_18V`/`SDA`).
pub const GPK0: Bank = Bank::at(soc::GPIO_LB_BASE + 0xA0);
/// GPK1, "left bottom" +0xC0: the fuel gauge's bit-banged bus, clock on pin 4 and data on pin 5
/// (`GPIO_FUEL_SCL_18V`/`SDA`, `gpio-exynos5410-3g-rev00.h:218`).
pub const GPK1: Bank = Bank::at(soc::GPIO_LB_BASE + 0xC0);
/// GPK2, "left bottom" +0xE0: the MAX77803's bit-banged bus, clock on pin 0 and data on pin 1
/// (`GPIO_IF_PMIC_SCL`/`SDA`, `gpio-exynos5410-3g-rev00.h:225`).
pub const GPK2: Bank = Bank::at(soc::GPIO_LB_BASE + 0xE0);
/// GPJ2, "left bottom" +0x40: pin 2 enables the WiFi chip (`GPIO_WLAN_EN`), pin 5 its Bluetooth
/// half (`GPIO_BT_EN`), `gpio-exynos5410-3g-rev00.h:188,192`.
pub const GPJ2: Bank = Bank::at(soc::GPIO_LB_BASE + 0x40);
/// GPJ3, "left bottom" +0x60: pin 7 wakes the Audience ES325 (`board-universal5410-2mic.c`
/// `gpio_wakeup`).
pub const GPJ3: Bank = Bank::at(soc::GPIO_LB_BASE + 0x60);
/// GPJ1, "left bottom" +0x20 (`exynos5410_gpios_LB`): pin 0 is the panel's reset, `GPIO_MLCD_RST`.
pub const GPJ1: Bank = Bank::at(soc::GPIO_LB_BASE + 0x20);

/// The GT-I9500's keys, from the vendor kernel's `mach-exynos/board-universal5410-input.c:
/// 922-948`: pressed reads low.
pub mod keys {
    use super::{GPX0, GPX2, Pin};

    /// Power key, `KEY_POWER`, GPX2(2).
    pub const POWER: Pin = GPX2.pin(2);
    /// Volume up, `KEY_VOLUMEUP`, GPX0(2).
    pub const VOLUME_UP: Pin = GPX0.pin(2);
    /// Volume down, `KEY_VOLUMEDOWN`, GPX0(3).
    pub const VOLUME_DOWN: Pin = GPX0.pin(3);
    /// Home key, `KEY_HOMEPAGE`, GPX0(5).
    pub const HOME: Pin = GPX0.pin(5);
}

impl Bank {
    /// The bank whose registers start at `base`.
    pub const fn at(base: usize) -> Self {
        Self { base }
    }

    /// The `DAT` register: the levels of all its pins, bit `n` for pin `n`. Pins on another
    /// function may read as their pads are or not at all, depending on the bank.
    pub fn levels(self) -> u32 {
        mmio::read(self.base + 0x4)
    }

    /// Pin `n` of this bank.
    ///
    /// # Panics
    ///
    /// If `n` is above 7.
    pub const fn pin(self, n: u8) -> Pin {
        assert!(n < 8);
        Pin { bank: self, n }
    }

    /// The address of its first register (`CON`).
    pub const fn base(self) -> usize {
        self.base
    }
}

/// Pull resistor setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Pull {
    /// None.
    None = 0,
    /// Pull-down.
    Down = 1,
    /// Pull-up.
    Up = 3,
}

/// Output drive strength, the `DRV` register's two bits per pin (`S5P_GPIO_DRVSTR_LV1`..`4`,
/// `plat-samsung/include/plat/gpio-cfg.h:196-199`: 1x, 2x, 3x, 4x).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Drive {
    /// `LV1`.
    X1 = 0,
    /// `LV2`.
    X2 = 2,
    /// `LV3`.
    X3 = 1,
    /// `LV4`.
    X4 = 3,
}

/// One pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    bank: Bank,
    n: u8,
}

impl Pin {
    /// Its bank.
    pub const fn bank(&self) -> Bank {
        self.bank
    }

    /// Its number in the bank, 0 to 7.
    pub const fn number(&self) -> u8 {
        self.n
    }

    fn con(&self) -> usize {
        self.bank.base
    }

    fn dat(&self) -> usize {
        self.bank.base + 0x4
    }

    fn pud(&self) -> usize {
        self.bank.base + 0x8
    }

    /// Makes the pin an input with the given pull.
    pub fn set_input(&self, pull: Pull) {
        let shift = u32::from(self.n) * 4;
        mmio::modify(self.con(), 0xF << shift, 0);
        let shift = u32::from(self.n) * 2;
        mmio::modify(self.pud(), 3 << shift, (pull as u32) << shift);
    }

    /// Makes the pin an output driving `high`.
    pub fn set_output(&self, high: bool) {
        self.write(high);
        let shift = u32::from(self.n) * 4;
        mmio::modify(self.con(), 0xF << shift, 1 << shift);
    }

    /// Drives the pin, if it is an output.
    pub fn write(&self, high: bool) {
        let bit = 1 << self.n;
        mmio::modify(self.dat(), bit, if high { bit } else { 0 });
    }

    /// The level of the pin.
    pub fn read(&self) -> bool {
        mmio::read(self.dat()) & (1 << self.n) != 0
    }

    /// The 4-bit function the pin is set to (0 input, 1 output, others peripherals).
    pub fn function(&self) -> u32 {
        (mmio::read(self.con()) >> (u32::from(self.n) * 4)) & 0xF
    }

    /// Sets the pin to the 4-bit function `function` (0 input, 1 output, others peripherals).
    pub fn set_function(&self, function: u32, pull: Pull) {
        let shift = u32::from(self.n) * 4;
        mmio::modify(self.con(), 0xF << shift, (function & 0xF) << shift);
        let shift = u32::from(self.n) * 2;
        mmio::modify(self.pud(), 3 << shift, (pull as u32) << shift);
    }

    /// Sets the pin's output drive strength.
    pub fn set_drive(&self, drive: Drive) {
        let shift = u32::from(self.n) * 2;
        mmio::modify(self.bank.base + 0xC, 3 << shift, (drive as u32) << shift);
    }

    /// The pull bits (`PUD`) of the pin: 0 none, 1 down, 3 up.
    pub fn pull_bits(&self) -> u32 {
        (mmio::read(self.pud()) >> (u32::from(self.n) * 2)) & 3
    }
}
