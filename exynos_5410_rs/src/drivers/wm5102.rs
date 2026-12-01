//! Wolfson WM5102 ("Arizona") audio codec on [`spi::SPI2`]: its power-up and register access.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-audio-w.c` (`MODE_WM5102_SPI`,
//! `arizona_platform_data`: `/RESET` on GPJ2(1), `LDOENA` on GPJ1(5), the interrupt on GPJ1(4);
//! SPI mode 0 at 10 MHz), `board-universal5410-pmic-sec.c` (all of its supplies are the
//! S2MPS11's LDO2, `vcc_1.8v_ap`, always on), `drivers/mfd/arizona-core.c` (`arizona_dev_init`,
//! `arizona_wait_for_boot`), `drivers/mfd/wm5102-tables.c` (`wm5102_spi_regmap`) and
//! `include/linux/mfd/arizona/registers.h`.
//!
//! # Bus format
//!
//! Registers have 32-bit addresses and 16-bit values. A transfer is the address, big-endian,
//! 16 bits of padding, then the value, big-endian; the address's top bit set means a read
//! (`regmap-spi.c` `read_flag_mask`), the value then coming from the codec.
//!
//! # Power-up
//!
//! The codec's core supply, DCVDD, comes from its own LDO1, which `LDOENA` switches on
//! (`arizona-ldo1.c`). [`Wm5102::power_up`] does what `arizona_dev_init` does with these
//! board's pins: `/RESET` low, DCVDD on, `/RESET` high, 1 ms, then the ID and revision, then
//! waits for the boot to finish (`BOOT_DONE_STS`, up to 5 ms) and acknowledges it.

use crate::drivers::gpio::{self, Pin, Pull};
use crate::drivers::mct::Mct;
use crate::drivers::spi::{self, Spi};

/// `ARIZONA_SOFTWARE_RESET`: reads the device ID.
pub const REG_SOFTWARE_RESET: u32 = 0x00;
/// `ARIZONA_DEVICE_REVISION`, bits 0-7.
pub const REG_DEVICE_REVISION: u32 = 0x01;
/// `ARIZONA_INTERRUPT_STATUS_5`.
pub const REG_INTERRUPT_STATUS_5: u32 = 0xD04;
/// `ARIZONA_INTERRUPT_RAW_STATUS_5`.
pub const REG_INTERRUPT_RAW_STATUS_5: u32 = 0xD23;
/// `ARIZONA_BOOT_DONE_STS` in both.
pub const BOOT_DONE: u16 = 1 << 8;
/// What [`REG_SOFTWARE_RESET`] reads on a WM5102.
pub const DEVICE_ID: u16 = 0x5102;

/// `/RESET`, low holds the codec in reset (`.reset`, GPJ2(1)).
pub const RESET: Pin = gpio::GPJ2.pin(1);
/// `LDOENA`, high switches the codec's LDO1, its DCVDD, on (`.ldoena`, `GPIO_CODEC_LDO_EN`).
pub const LDO_ENABLE: Pin = gpio::GPJ1.pin(5);
/// The codec's interrupt line, `IRQ_EINT(21)`, high while active (`.irq_flags`).
pub const IRQ: Pin = gpio::GPJ1.pin(4);
/// The kernel asks for 10 MHz (`max_speed_hz`).
pub const BUS_MAX_HZ: u32 = 10_000_000;
/// Polls of [`REG_INTERRUPT_RAW_STATUS_5`], 1 ms apart (`arizona_wait_for_boot`).
const BOOT_POLLS: u32 = 5;

/// Why a codec operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// On the bus.
    Spi(spi::Error),
    /// The ID register read something else.
    WrongId(u16),
    /// `BOOT_DONE_STS` did not come up; the raw status read last.
    BootTimeout(u16),
}

impl From<spi::Error> for Error {
    fn from(error: spi::Error) -> Self {
        Error::Spi(error)
    }
}

/// What [`Wm5102::power_up`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// The SPI bus clock, Hz.
    pub bus_hz: u32,
    /// [`REG_DEVICE_REVISION`], bits 0-7: 0 is rev A, 1 rev B and so on.
    pub revision: u8,
    /// Polls until `BOOT_DONE_STS`, 1 ms apart.
    pub boot_polls: u32,
}

/// The pins as they are: function, pull bits and level of `/RESET`, `LDOENA`, the interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins {
    /// [`RESET`].
    pub reset: (u32, u32, bool),
    /// [`LDO_ENABLE`].
    pub ldo_enable: (u32, u32, bool),
    /// [`IRQ`].
    pub irq: (u32, u32, bool),
}

/// Reads the codec's pins, changing nothing.
pub fn pins() -> Pins {
    let state = |pin: Pin| (pin.function(), pin.pull_bits(), pin.read());
    Pins { reset: state(RESET), ldo_enable: state(LDO_ENABLE), irq: state(IRQ) }
}

/// The codec.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wm5102 {
    bus: Spi,
}

impl Default for Wm5102 {
    fn default() -> Self {
        Self::new()
    }
}

impl Wm5102 {
    /// The GT-I9500's codec, on [`spi::SPI2`].
    pub const fn new() -> Self {
        Self { bus: spi::SPI2 }
    }

    /// The bus it is on.
    pub const fn bus(&self) -> Spi {
        self.bus
    }

    /// Holds the codec in reset and switches its DCVDD off.
    pub fn power_down(&self) {
        RESET.set_output(false);
        LDO_ENABLE.set_output(false);
    }

    /// Sets the bus up, takes the codec through reset, checks its ID and waits for its boot.
    pub fn power_up(&self) -> Result<Info, Error> {
        let mct = Mct::new();
        let bus_hz = self.bus.init(spi::Mode::Mode0, BUS_MAX_HZ);
        IRQ.set_input(Pull::None);
        RESET.set_output(false);
        LDO_ENABLE.set_output(true);
        // LDO1's start-up on a WM5102 (`arizona_ldo_enable_time`).
        mct.delay_us(1500);
        RESET.write(true);
        mct.delay_ms(1);

        let id = self.read(REG_SOFTWARE_RESET)?;
        if id != DEVICE_ID {
            return Err(Error::WrongId(id));
        }
        let revision = self.read(REG_DEVICE_REVISION)? as u8;

        let mut raw = 0;
        for poll in 1..=BOOT_POLLS {
            raw = self.read(REG_INTERRUPT_RAW_STATUS_5)?;
            if raw & BOOT_DONE != 0 {
                self.write(REG_INTERRUPT_STATUS_5, BOOT_DONE)?;
                return Ok(Info { bus_hz, revision, boot_polls: poll });
            }
            mct.delay_ms(1);
        }
        Err(Error::BootTimeout(raw))
    }

    /// Reads register `reg`.
    pub fn read(&self, reg: u32) -> Result<u16, Error> {
        let a = (reg | 1 << 31).to_be_bytes();
        let tx = [a[0], a[1], a[2], a[3], 0, 0, 0, 0];
        let mut rx = [0; 8];
        self.bus.transfer(&tx, &mut rx)?;
        Ok(u16::from_be_bytes([rx[6], rx[7]]))
    }

    /// Writes `value` to register `reg`.
    pub fn write(&self, reg: u32, value: u16) -> Result<(), Error> {
        let a = (reg & !(1 << 31)).to_be_bytes();
        let v = value.to_be_bytes();
        let tx = [a[0], a[1], a[2], a[3], 0, 0, v[0], v[1]];
        let mut rx = [0; 8];
        self.bus.transfer(&tx, &mut rx)?;
        Ok(())
    }

    /// Reads `buffer.len()` registers from `first` on, one transfer each.
    pub fn read_many(&self, first: u32, buffer: &mut [u16]) -> Result<(), Error> {
        for (i, value) in buffer.iter_mut().enumerate() {
            *value = self.read(first + i as u32)?;
        }
        Ok(())
    }
}
