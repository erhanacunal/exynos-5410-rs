//! The Broadcom BCM4335 WiFi chip (802.11ac, Bluetooth in the same package), on DW MMC
//! channel 1 as an SDIO card: power, the card's start, its backplane, the chip's ID and cores.
//! Loading and running its firmware comes later.
//!
//! # Sources
//!
//! Broadcom publishes no description of this interface. The board's wiring and power sequence
//! are the vendor kernel's `mach-exynos/board-universal5410-wlan.c` (`brcm_wlan_power`,
//! `wlan_sdio_on_table`) and `gpio-exynos5410-3g-rev00.h`; the kernel's driver is
//! `drivers/net/wireless/bcmdhd/` (`CONFIG_BCM4335`). The backplane access and the core scan are
//! the Exynos 4412 sibling crate's BCM4334 driver, itself from Linux's `brcmfmac` (ISC
//! license), whose `chip.c` and `sdio.c` are the reference for the register names here.
//!
//! # Power
//!
//! `GPIO_WLAN_EN` (GPJ2(2)) is the chip's only switch: its supplies come from the battery,
//! always on. For a B0 chip the kernel first raises `GPIO_BT_EN` (GPJ2(5)) for 100 ms if it is
//! low ("Xtal start up workaround", `ENABLE_4335BT_WAR`) and drops it again after; the kernel
//! assumes B0 until it knows (`is4335_revb0 = true`), and so does [`power_on`].
//!
//! One core at a time, like [`Sdio`].

use crate::drivers::dw_mmc::{self, DwMmc};
use crate::drivers::gpio::{self, Drive, Pin, Pull};
use crate::drivers::mct::Mct;
use crate::drivers::sdio::{self, Sdio};

/// `GPIO_WLAN_EN`, GPJ2(2): high runs the chip.
pub const WLAN_ENABLE: Pin = gpio::GPJ2.pin(2);
/// `GPIO_BT_EN`, GPJ2(5).
pub const BT_ENABLE: Pin = gpio::GPJ2.pin(5);
/// `GPIO_WLAN_HOST_WAKE`, GPX2(0): the chip's line to the host, pulled down.
pub const HOST_WAKE: Pin = gpio::GPX2.pin(0);
/// The SDIO pins: clock, command, data 0-3 (`GPIO_WLAN_SDIO_*`), function 2.
pub const SDIO_PINS: [Pin; 6] = [
    gpio::GPC1.pin(0),
    gpio::GPC1.pin(1),
    gpio::GPC1.pin(3),
    gpio::GPC1.pin(4),
    gpio::GPC1.pin(5),
    gpio::GPC1.pin(6),
];
const SDIO_FUNCTION: u32 = 2;
/// The channel's other pins, which the kernel's `exynos_dwmci1_cfg_gpio(4)` also puts on
/// function 2, pulled up (`board-universal5410-mmc.c:253-286`): GPC1(2), GPD1(1), and the 8-bit
/// lane's D4-D7 on GPD1(4-7). SBOOT leaves them inputs, and then a 4-bit read starts four clocks
/// early: the bytes arrive two late after `ff f0`, with a CRC error, though the bus itself is
/// clean (`wifi_test`, which traced it through GPC1's `DAT` register). The controller looks at
/// D4-D7 even with a 4-bit `CTYPE`, it seems.
pub const OTHER_PINS: [Pin; 6] =
    [gpio::GPC1.pin(2), gpio::GPD1.pin(1), gpio::GPD1.pin(4), gpio::GPD1.pin(5), gpio::GPD1.pin(6), gpio::GPD1.pin(7)];

/// `brcm_wlan_power`'s wait with `BT_EN` raised, ms.
const BT_WORKAROUND_MS: u64 = 100;
/// After `WLAN_EN` goes high, before the card is asked for (`brcm_wlan_set_carddetect` waits 10
/// ms and Linux's card detection 200 ms more), ms.
const POWER_UP_MS: u64 = 210;

/// Identification rate.
pub const IDENTIFY_HZ: u32 = 400_000;
/// Default speed's limit; above it needs high speed, up to 50 MHz.
pub const DEFAULT_SPEED_MAX_HZ: u32 = 25_000_000;

const FUNCTION1: u8 = 1;
const FUNCTION2: u8 = 2;
const FUNCTION1_BLOCK_SIZE: u16 = 64;
const FUNCTION2_BLOCK_SIZE: u16 = 512;
const FUNCTION1_READY_MS: u64 = 1000;

/// Function 1 registers (`brcmfmac/sdio.h` `SBSDIO_*`).
const REG_WINDOW_LOW: u32 = 0x1000A;
const REG_CHIP_CLOCK: u32 = 0x1000E;
const REG_PULL_UPS: u32 = 0x1000F;
/// `SBSDIO_ALP_AVAIL_REQ | SBSDIO_FORCE_HW_CLKREQ_OFF`.
const CLOCK_REQUEST_ALP: u8 = 0x08 | 0x20;
const CLOCK_ALP_AVAILABLE: u8 = 0x40;
const CLOCK_AVAILABLE_BITS: u8 = 0xC0;
/// `SBSDIO_FORCE_ALP | SBSDIO_FORCE_HW_CLKREQ_OFF`.
const CLOCK_FORCE_ALP: u8 = 0x01 | 0x20;
const CLOCK_TIMEOUT_MS: u64 = 1000;
const CLOCK_FORCE_SETTLE_US: u64 = 65;

/// The backplane window: 32 KiB, the high bits set through `REG_WINDOW_*`.
const WINDOW_OFFSET_MASK: u32 = 0x7FFF;
const WINDOW_ACCESS_32BIT: u32 = 0x8000;
const WINDOW_MASK: u32 = 0xFFFF_8000;

/// The chip common core, where the ID register is (`SI_ENUM_BASE`).
const ENUM_BASE: u32 = 0x1800_0000;
/// `BRCM_CC_4335_CHIP_ID`.
pub const CHIP_ID_4335: u16 = 0x4335;
const CC_EROM_POINTER: u32 = 0xFC;

const DESC_TYPE_MASK: u32 = 0xF;
const DESC_VALID: u32 = 0x1;
const DESC_COMPONENT: u32 = 0x1;
const DESC_MASTER_PORT: u32 = 0x3;
const DESC_ADDRESS: u32 = 0x5;
const DESC_SIZE_GT32: u32 = 0x8;
const DESC_END: u32 = 0xF;
const COMP_PART_SHIFT: u32 = 8;
const COMP_PART_MASK: u32 = 0xFFF;
const COMP_REVISION_SHIFT: u32 = 24;
const COMP_SWRAP_SHIFT: u32 = 19;
const COMP_MWRAP_SHIFT: u32 = 14;
const COMP_WRAP_MASK: u32 = 0x1F;
const SLAVE_BASE_MASK: u32 = 0xFFFF_F000;
const SLAVE_TYPE_SHIFT: u32 = 6;
const SLAVE_TYPE_MASK: u32 = 0x3;
const SLAVE_TYPE_SLAVE: u32 = 0;
const SLAVE_TYPE_SWRAP: u32 = 2;
const SLAVE_TYPE_MWRAP: u32 = 3;
const SLAVE_SIZE_SHIFT: u32 = 4;
const SLAVE_SIZE_MASK: u32 = 0x3;
const SLAVE_SIZE_8K: u32 = 1;
const SLAVE_SIZE_DESC: u32 = 3;
const EROM_MAX_ENTRIES: u32 = 1024;

/// Core kinds (`include/brcm_hw_ids.h` `BCMA_CORE_*`).
pub mod core_id {
    /// Chip common.
    pub const COMMON: u16 = 0x800;
    /// Internal memory (not on chips with an ARM CR4, whose RAM is its own).
    pub const INTERNAL_MEMORY: u16 = 0x80E;
    /// The 802.11 MAC and PHY.
    pub const IEEE80211: u16 = 0x812;
    /// The power management unit.
    pub const PMU: u16 = 0x827;
    /// The SDIO device core.
    pub const SDIO: u16 = 0x829;
    /// ARM Cortex-M3 (BCM4334 and older).
    pub const ARM_CM3: u16 = 0x82A;
    /// ARM Cortex-R4 (BCM4335): runs the firmware from its own RAM.
    pub const ARM_CR4: u16 = 0x83E;
    /// The global coexistence interface.
    pub const GCI: u16 = 0x840;
}

/// Most cores a scan keeps.
pub const MAX_CORES: usize = 16;

/// Why a chip operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The host failed.
    Host(dw_mmc::Error),
    /// The card protocol failed.
    Sdio(sdio::Error),
    /// The chip's clock control did not take the request: asked, read.
    ClockControl(u8, u8),
    /// The slow clock (ALP) did not come up: the register's last value.
    AlpTimeout(u8),
    /// The core table is not one this code reads.
    BadCoreTable,
}

impl From<dw_mmc::Error> for Error {
    fn from(error: dw_mmc::Error) -> Self {
        Self::Host(error)
    }
}

impl From<sdio::Error> for Error {
    fn from(error: sdio::Error) -> Self {
        Self::Sdio(error)
    }
}

/// The chip's ID register (chip common, offset 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChipId(pub u32);

impl ChipId {
    /// The chip's number, 0x4335.
    pub const fn chip(&self) -> u16 {
        self.0 as u16
    }

    /// Its revision: 0 is A0, 1 is B0 (the kernel's `_a0` firmware is for 0).
    pub const fn revision(&self) -> u8 {
        ((self.0 >> 16) & 0xF) as u8
    }

    /// The package option, bits 20-23.
    pub const fn package(&self) -> u8 {
        ((self.0 >> 20) & 0xF) as u8
    }

    /// The backplane type: 1 is AXI (`SOCI_AI`).
    pub const fn backplane_type(&self) -> u8 {
        ((self.0 >> 28) & 0xF) as u8
    }
}

/// One core on the chip's backplane.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Core {
    /// Its kind ([`core_id`]).
    pub id: u16,
    /// Its revision.
    pub revision: u8,
    /// Its registers.
    pub base: u32,
    /// Its wrapper, which resets it and gates its clock.
    pub wrapper: u32,
}

/// The pins and lines, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinState {
    /// `WLAN_EN`: function, level.
    pub wlan_enable: (u32, bool),
    /// `BT_EN`: function, level.
    pub bt_enable: (u32, bool),
    /// `HOST_WAKE`: function, pull bits, level.
    pub host_wake: (u32, u32, bool),
    /// The SDIO pins' functions.
    pub sdio: [u32; 6],
}

/// The pins as they are.
pub fn pin_state() -> PinState {
    PinState {
        wlan_enable: (WLAN_ENABLE.function(), WLAN_ENABLE.read()),
        bt_enable: (BT_ENABLE.function(), BT_ENABLE.read()),
        host_wake: (
            HOST_WAKE.function(),
            HOST_WAKE.pull_bits(),
            HOST_WAKE.read(),
        ),
        sdio: SDIO_PINS.map(|pin| pin.function()),
    }
}

/// Holds the chip in reset (`WLAN_EN` low) and puts the SDIO pins back to inputs, as the
/// kernel's off tables do.
pub fn power_off() {
    WLAN_ENABLE.set_output(false);
    for pin in SDIO_PINS {
        pin.set_input(Pull::None);
    }
}

/// Powers the chip up as `brcm_wlan_power(1, true)` and `brcm_wlan_set_carddetect(1)` do, and
/// waits for it to start. Returns whether the B0 workaround raised `BT_EN`.
pub fn power_on() -> bool {
    let mct = Mct::new();
    WLAN_ENABLE.set_output(false);
    HOST_WAKE.set_input(Pull::Down);
    let workaround = !BT_ENABLE.read() || BT_ENABLE.function() != 1;
    if workaround {
        BT_ENABLE.set_output(true);
        mct.delay_ms(BT_WORKAROUND_MS);
    }
    mct.delay_us(200);
    WLAN_ENABLE.set_output(true);
    if workaround {
        BT_ENABLE.set_output(false);
    }
    for pin in SDIO_PINS {
        pin.set_function(SDIO_FUNCTION, Pull::None);
        pin.set_drive(Drive::X4);
    }
    for pin in OTHER_PINS {
        pin.set_function(SDIO_FUNCTION, Pull::Up);
        pin.set_drive(Drive::X4);
    }
    mct.delay_ms(POWER_UP_MS);
    workaround
}

/// The chip, its card started.
#[derive(Clone, Copy, Debug)]
pub struct Bcm4335 {
    card: Sdio,
    window: u32,
    cores: [Core; MAX_CORES],
    core_count: usize,
}

impl Bcm4335 {
    /// Starts the card on a chip just powered by [`power_on`]: the host from reset, 1 bit at
    /// 400 kHz, then 4 bits if `four_bits` at the highest rate not above `data_hz` (switching
    /// the card to high speed first above [`DEFAULT_SPEED_MAX_HZ`]), block sizes, function 1 on.
    /// Returns the rate too.
    pub fn start(host: DwMmc, data_hz: u32, four_bits: bool) -> Result<(Self, u32), Error> {
        host.init()?;
        host.set_clock(IDENTIFY_HZ)?;
        let card = Sdio::start(host)?;
        if four_bits {
            card.set_bus_4bit()?;
        }
        if data_hz > DEFAULT_SPEED_MAX_HZ {
            card.enable_high_speed()?;
        }
        let rate = host.set_clock(data_hz)?;
        card.set_block_size(FUNCTION1, FUNCTION1_BLOCK_SIZE)?;
        card.set_block_size(FUNCTION2, FUNCTION2_BLOCK_SIZE)?;
        card.enable_function(FUNCTION1, FUNCTION1_READY_MS)?;
        let chip = Self {
            card,
            window: u32::MAX,
            cores: [Core::default(); MAX_CORES],
            core_count: 0,
        };
        Ok((chip, rate))
    }

    /// The card under the chip.
    pub const fn card(&self) -> Sdio {
        self.card
    }

    fn set_window(&mut self, address: u32) -> Result<(), Error> {
        let window = address & WINDOW_MASK;
        if window != self.window {
            for (i, byte) in window.to_le_bytes()[1..].iter().enumerate() {
                self.card
                    .write_byte(FUNCTION1, REG_WINDOW_LOW + i as u32, *byte)?;
            }
            self.window = window;
        }
        Ok(())
    }

    /// Reads a 32-bit register of the backplane.
    pub fn read_register(&mut self, address: u32) -> Result<u32, Error> {
        self.set_window(address)?;
        let offset = (address & WINDOW_OFFSET_MASK) | WINDOW_ACCESS_32BIT;
        let mut bytes = [0; 4];
        self.card.read(
            FUNCTION1,
            offset,
            true,
            usize::from(FUNCTION1_BLOCK_SIZE),
            &mut bytes,
        )?;
        Ok(u32::from_le_bytes(bytes))
    }

    /// Writes a 32-bit register of the backplane.
    pub fn write_register(&mut self, address: u32, value: u32) -> Result<(), Error> {
        self.set_window(address)?;
        let offset = (address & WINDOW_OFFSET_MASK) | WINDOW_ACCESS_32BIT;
        self.card.write(
            FUNCTION1,
            offset,
            true,
            usize::from(FUNCTION1_BLOCK_SIZE),
            &value.to_le_bytes(),
        )?;
        Ok(())
    }

    /// Starts the chip's slow clock (ALP) and forces it on, as `brcmf_sdio_probe_attach` does.
    /// Returns the clock control register.
    pub fn start_slow_clock(&self) -> Result<u8, Error> {
        let mct = Mct::new();
        self.card
            .write_byte(FUNCTION1, REG_CHIP_CLOCK, CLOCK_REQUEST_ALP)?;
        let mut value = self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?;
        if value & !CLOCK_AVAILABLE_BITS != CLOCK_REQUEST_ALP {
            return Err(Error::ClockControl(CLOCK_REQUEST_ALP, value));
        }
        let begin = mct.micros();
        while value & CLOCK_ALP_AVAILABLE == 0 {
            if mct.micros() - begin > CLOCK_TIMEOUT_MS * 1000 {
                return Err(Error::AlpTimeout(value));
            }
            value = self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?;
        }
        self.card
            .write_byte(FUNCTION1, REG_CHIP_CLOCK, CLOCK_FORCE_ALP)?;
        mct.delay_us(CLOCK_FORCE_SETTLE_US);
        self.card.write_byte(FUNCTION1, REG_PULL_UPS, 0)?;
        Ok(self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?)
    }

    /// Reads the chip's ID register. Needs the slow clock.
    pub fn chip_id(&mut self) -> Result<ChipId, Error> {
        Ok(ChipId(self.read_register(ENUM_BASE)?))
    }

    /// The cores found by [`scan_cores`](Self::scan_cores).
    pub fn cores(&self) -> &[Core] {
        &self.cores[..self.core_count]
    }

    fn next_descriptor(&mut self, at: &mut u32) -> Result<(u32, u32), Error> {
        let value = self.read_register(*at)?;
        *at += 4;
        let mut kind = value & DESC_TYPE_MASK;
        if kind & !DESC_SIZE_GT32 == DESC_ADDRESS {
            kind = DESC_ADDRESS;
        }
        Ok((value, kind))
    }

    /// The registers and wrapper of the component just read; `None` if it has neither.
    fn core_addresses(&mut self, at: &mut u32) -> Result<Option<(u32, u32)>, Error> {
        let (_, first) = self.next_descriptor(at)?;
        let wrapper_type = match first {
            DESC_MASTER_PORT => SLAVE_TYPE_MWRAP,
            DESC_ADDRESS => {
                *at -= 4;
                SLAVE_TYPE_SWRAP
            }
            _ => {
                *at -= 4;
                return Ok(None);
            }
        };
        let (mut base, mut wrapper) = (0, 0);
        for _ in 0..EROM_MAX_ENTRIES {
            let (value, kind) = self.next_descriptor(at)?;
            match kind {
                DESC_END => {
                    *at -= 4;
                    return Ok(None);
                }
                DESC_COMPONENT => {
                    *at -= 4;
                    return Ok(Some((base, wrapper)));
                }
                DESC_ADDRESS => {}
                _ => continue,
            }
            if value & DESC_SIZE_GT32 != 0 {
                self.next_descriptor(at)?;
            }
            let size = (value >> SLAVE_SIZE_SHIFT) & SLAVE_SIZE_MASK;
            if size == SLAVE_SIZE_DESC {
                let (size_entry, _) = self.next_descriptor(at)?;
                if size_entry & DESC_SIZE_GT32 != 0 {
                    self.next_descriptor(at)?;
                }
            }
            if size <= SLAVE_SIZE_8K {
                let slave = (value >> SLAVE_TYPE_SHIFT) & SLAVE_TYPE_MASK;
                if base == 0 && slave == SLAVE_TYPE_SLAVE {
                    base = value & SLAVE_BASE_MASK;
                }
                if wrapper == 0 && slave == wrapper_type {
                    wrapper = value & SLAVE_BASE_MASK;
                }
            }
            if base != 0 && wrapper != 0 {
                return Ok(Some((base, wrapper)));
            }
        }
        Err(Error::BadCoreTable)
    }

    /// Reads the chip's core table (its enumeration ROM, `brcmf_chip_dmp_erom_scan`).
    pub fn scan_cores(&mut self) -> Result<&[Core], Error> {
        let mut at = self.read_register(ENUM_BASE + CC_EROM_POINTER)?;
        self.core_count = 0;
        for _ in 0..EROM_MAX_ENTRIES {
            let (value, kind) = self.next_descriptor(&mut at)?;
            if kind == DESC_END {
                return Ok(self.cores());
            }
            if value & DESC_VALID == 0 || kind != DESC_COMPONENT {
                continue;
            }
            let id = ((value >> COMP_PART_SHIFT) & COMP_PART_MASK) as u16;
            let (second, second_kind) = self.next_descriptor(&mut at)?;
            if second_kind != DESC_COMPONENT {
                return Err(Error::BadCoreTable);
            }
            let wrappers = ((second >> COMP_MWRAP_SHIFT) & COMP_WRAP_MASK)
                + ((second >> COMP_SWRAP_SHIFT) & COMP_WRAP_MASK);
            if wrappers == 0 && id != core_id::PMU && id != core_id::GCI {
                continue;
            }
            let Some((base, wrapper)) = self.core_addresses(&mut at)? else {
                continue;
            };
            let revision = (second >> COMP_REVISION_SHIFT) as u8;
            *self
                .cores
                .get_mut(self.core_count)
                .ok_or(Error::BadCoreTable)? = Core {
                id,
                revision,
                base,
                wrapper,
            };
            self.core_count += 1;
        }
        Err(Error::BadCoreTable)
    }
}
