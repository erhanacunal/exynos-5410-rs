//! The GT-I9500's touch screen: a Synaptics controller speaking RMI4 over I2C0 at 0x20.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-input.c` (`synaptics_tsp_init`,
//! `synaptics_power`, `rmi4_platformdata`: 1080x1920, attention on GPX1(6) active low) and
//! `drivers/input/touchscreen/synaptics_i2c_rmi.c` (register access, the PDT scan, F12).
//!
//! RMI4 in short: registers are 16-bit addresses, the high byte a page chosen by writing
//! register 0xFF. Each page's Page Description Table, from 0xE9 down in 6-byte entries (query,
//! command, control and data base, interrupt source count and version, function number), lists
//! the functions on that page. F01 is the device itself (status, interrupt status, product ID);
//! F12 (or F11 on older firmware) is the 2D sensor, whose data are the fingers.
//!
//! Supplies (`board-universal5410-pmic-sec.c`): LDO32 `touch_1.8v` and LDO17 `tsp_avdd` (3.3 V),
//! both off as SBOOT leaves them (measured with `pmic_test`). `synaptics_power` turns them on
//! in that order, LDO17 in the "on with `PWREN`" mode, and the driver waits 150 ms
//! (`SYNAPTICS_POWER_MARGIN_TIME`) before talking to the controller.

use core::cell::Cell;

use crate::drivers::eint::Eint;
use crate::drivers::gpio::{self, Pin, Pull};
use crate::drivers::hsi2c;
use crate::drivers::i2c::{self, I2c};
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{self, Mode, S2mps11};

/// The controller's 7-bit address on I2C0.
pub const ADDRESS: u8 = 0x20;
/// Attention (`GPIO_TSP_nINT_SECURE`, GPX1(6)): low while the controller has data.
pub const ATTENTION: Pin = gpio::GPX1.pin(6);
/// Attention as a wake-up interrupt: EINT14, combiner group 31. The kernel triggers it while
/// low (`IRQF_TRIGGER_LOW`) with the pin pulled up.
pub const ATTENTION_LINE: Eint = Eint::of(ATTENTION);
/// Fingers read at most (`F12_FINGERS_TO_SUPPORT`).
pub const MAX_FINGERS: usize = 10;
/// Functions [`Touch::scan`] records at most.
pub const MAX_FUNCTIONS: usize = 16;

const PAGE_SELECT: u8 = 0xFF;
const PDT_START: u8 = 0xE9;
const PDT_END: u8 = 0x0A;
const PDT_ENTRY_SIZE: u8 = 6;
/// Pages scanned (`PAGES_TO_SERVICE`).
const PAGES: u8 = 10;
/// The power-up wait (`SYNAPTICS_POWER_MARGIN_TIME`), ms.
const POWER_UP_MS: u64 = 150;
/// F12 report enables (`synaptics_rmi4_f12_set_enables`, `RPT_DEFAULT | RPT_WX | RPT_WY`):
/// type and status, X, Y, width X, width Y: 7 bytes per finger.
const F12_REPORT_ENABLES: u8 = 0xDF;
const F12_FINGER_SIZE: usize = 7;

/// Why a touch operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// On I2C0.
    Bus(i2c::Error),
    /// Talking to the PMIC.
    Pmic(hsi2c::Error),
    /// A supply did not take the mode it was given: its state read back.
    Supply(s2mps11::Ldo),
    /// The controller has no F12 in its PDT.
    NoF12,
}

impl From<i2c::Error> for Error {
    fn from(error: i2c::Error) -> Self {
        Error::Bus(error)
    }
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Error::Pmic(error)
    }
}

/// One function from a Page Description Table (`synaptics_rmi4_fn_desc`), with full 16-bit
/// addresses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Function {
    /// Function number: 0x01, 0x11, 0x12, 0x1A, 0x34, 0x51, 0x54...
    pub number: u8,
    /// Query registers.
    pub query: u16,
    /// Command registers.
    pub command: u16,
    /// Control registers.
    pub control: u16,
    /// Data registers.
    pub data: u16,
    /// Interrupt sources (bits 0-2 of the entry's fifth byte).
    pub interrupt_sources: u8,
    /// Function version (bits 5-6).
    pub version: u8,
    /// Its first bit in the interrupt status registers: the sources of the functions before it.
    pub interrupt_bit: u8,
}

/// The 2D sensor as set up by [`Touch::setup_f12`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct F12 {
    /// Where the finger records start (data register 1).
    pub fingers_address: u16,
    /// Fingers reported (`max_reported_objects`, at most [`MAX_FINGERS`]).
    pub fingers: usize,
    /// Highest X and Y the sensor reports.
    pub max_x: u16,
    #[allow(missing_docs)]
    pub max_y: u16,
    /// Receive and transmit electrodes (control 8).
    pub rx: u8,
    #[allow(missing_docs)]
    pub tx: u8,
}

/// One finger slot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Finger {
    /// 0 none, 1 finger, 2 finger (inaccurate), 3 palm, 6 glove.
    pub status: u8,
    /// Position in sensor units (0 to `max_x`, `max_y`: the screen's pixels on this phone).
    pub x: u16,
    #[allow(missing_docs)]
    pub y: u16,
    /// Contact width along X and Y.
    pub wx: u8,
    #[allow(missing_docs)]
    pub wy: u8,
}

impl Finger {
    /// Whether something touches in this slot.
    pub fn is_down(&self) -> bool {
        self.status != 0
    }
}

/// The controller.
pub struct Touch {
    bus: I2c,
    page: Cell<Option<u8>>,
}

impl Default for Touch {
    fn default() -> Self {
        Self::new()
    }
}

fn set_supply(pmic: &S2mps11, number: u8, mode: Mode) -> Result<(), Error> {
    let ldo = pmic.set_ldo_mode(number, mode)?;
    if ldo.mode != mode {
        return Err(Error::Supply(ldo));
    }
    Ok(())
}

impl Touch {
    /// The GT-I9500's touch controller on I2C0.
    pub const fn new() -> Self {
        Self {
            bus: I2c::new(0),
            page: Cell::new(None),
        }
    }

    /// The bus.
    pub fn bus(&self) -> I2c {
        self.bus
    }

    /// Powers the controller (LDO32, then LDO17), waits for it to start, sets I2C0 up at
    /// 400 kHz and the attention pin as an input with pull-up (`synaptics_power`,
    /// `synaptics_tsp_init`). Sets HS-I2C1 up for the PMIC.
    pub fn power_on(&self) -> Result<(), Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        set_supply(&pmic, s2mps11::LDO_TOUCH_1V8, Mode::On)?;
        set_supply(&pmic, s2mps11::LDO_TSP_AVDD, Mode::OnWithPwren)?;
        ATTENTION.set_input(Pull::Up);
        self.bus.init(i2c::DEFAULT_SPEED_HZ);
        self.page.set(None);
        Mct::new().delay_ms(POWER_UP_MS);
        Ok(())
    }

    /// Turns the supplies off (LDO32, LDO17).
    pub fn power_off(&self) -> Result<(), Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        set_supply(&pmic, s2mps11::LDO_TOUCH_1V8, Mode::Off)?;
        set_supply(&pmic, s2mps11::LDO_TSP_AVDD, Mode::Off)?;
        self.page.set(None);
        Ok(())
    }

    fn select_page(&self, address: u16) -> Result<(), Error> {
        let page = (address >> 8) as u8;
        if self.page.get() != Some(page) {
            self.page.set(None);
            self.bus.write(ADDRESS, &[PAGE_SELECT, page])?;
            self.page.set(Some(page));
        }
        Ok(())
    }

    /// Reads `buffer.len()` registers from `address` (page and register).
    pub fn read(&self, address: u16, buffer: &mut [u8]) -> Result<(), Error> {
        self.select_page(address)?;
        Ok(self.bus.write_read(ADDRESS, &[address as u8], buffer)?)
    }

    /// Writes up to 15 registers from `address`.
    ///
    /// # Panics
    ///
    /// If `bytes` is longer than 15.
    pub fn write(&self, address: u16, bytes: &[u8]) -> Result<(), Error> {
        assert!(bytes.len() < 16);
        self.select_page(address)?;
        let mut message = [0u8; 16];
        message[0] = address as u8;
        message[1..=bytes.len()].copy_from_slice(bytes);
        Ok(self.bus.write(ADDRESS, &message[..=bytes.len()])?)
    }

    /// Scans the Page Description Tables of pages 0-9 (`synaptics_rmi4_query_device`) into
    /// `functions`; returns how many were found.
    pub fn scan(&self, functions: &mut [Function; MAX_FUNCTIONS]) -> Result<usize, Error> {
        let mut count = 0;
        let mut interrupt_bit = 0u8;
        for page in 0..PAGES {
            let mut entry = PDT_START;
            while entry > PDT_END {
                let base = (page as u16) << 8;
                let mut raw = [0u8; 6];
                self.read(base | entry as u16, &mut raw)?;
                if raw[5] == 0 || raw[5] == 0xFF {
                    break;
                }
                if count < MAX_FUNCTIONS {
                    functions[count] = Function {
                        number: raw[5],
                        query: base | raw[0] as u16,
                        command: base | raw[1] as u16,
                        control: base | raw[2] as u16,
                        data: base | raw[3] as u16,
                        interrupt_sources: raw[4] & 0x7,
                        version: (raw[4] >> 5) & 0x3,
                        interrupt_bit,
                    };
                    count += 1;
                }
                interrupt_bit += raw[4] & 0x7;
                entry -= PDT_ENTRY_SIZE;
            }
        }
        Ok(count)
    }

    /// F01's product ID (query registers 11-20), ASCII, NUL-padded.
    pub fn product_id(&self, f01: &Function) -> Result<[u8; 10], Error> {
        let mut id = [0u8; 10];
        self.read(f01.query + 11, &mut id)?;
        Ok(id)
    }

    /// Reads and so clears F01's interrupt status (data register 1): which functions have
    /// data, one bit per source ([`Function::interrupt_bit`]). Attention goes high again.
    pub fn interrupt_status(&self, f01: &Function) -> Result<u8, Error> {
        let mut status = [0u8];
        self.read(f01.data + 1, &mut status)?;
        Ok(status[0])
    }

    /// Sets the 2D sensor up as `synaptics_rmi4_f12_init` does: finds its control registers
    /// from query 5, reads the sensor size (control 8) and the number of fingers (control 23),
    /// writes the report enables (control 28), and finds the finger records (query 8).
    pub fn setup_f12(&self, f12: &Function) -> Result<F12, Error> {
        let mut query_5 = [0u8; 5];
        self.read(f12.query + 5, &mut query_5)?;
        let present = u32::from_le_bytes([query_5[1], query_5[2], query_5[3], query_5[4]]);
        let control = |n: u32| f12.control + (present & ((1 << n) - 1)).count_ones() as u16;
        let mut ctrl_8 = [0u8; 14];
        self.read(control(8), &mut ctrl_8)?;
        let mut ctrl_23 = [0u8; 2];
        self.read(control(23), &mut ctrl_23)?;
        self.write(control(28), &[F12_REPORT_ENABLES])?;
        let mut query_8 = [0u8; 2];
        self.read(f12.query + 8, &mut query_8)?;
        Ok(F12 {
            fingers_address: f12.data + (query_8[1] & 1) as u16,
            fingers: (ctrl_23[1] as usize).min(MAX_FINGERS),
            max_x: u16::from_le_bytes([ctrl_8[0], ctrl_8[1]]),
            max_y: u16::from_le_bytes([ctrl_8[2], ctrl_8[3]]),
            rx: ctrl_8[12],
            tx: ctrl_8[13],
        })
    }

    /// Reads the finger slots (`synaptics_rmi4_f12_abs_report`); returns how many are down.
    /// A slot with a status but no width is left out, as the kernel does.
    pub fn read_fingers(
        &self,
        f12: &F12,
        fingers: &mut [Finger; MAX_FINGERS],
    ) -> Result<usize, Error> {
        let mut raw = [0u8; MAX_FINGERS * F12_FINGER_SIZE];
        let length = f12.fingers * F12_FINGER_SIZE;
        if length > 0 {
            self.read(f12.fingers_address, &mut raw[..length])?;
        }
        let mut down = 0;
        for (i, finger) in fingers.iter_mut().enumerate() {
            let r = &raw[i * F12_FINGER_SIZE..(i + 1) * F12_FINGER_SIZE];
            *finger = if i < f12.fingers && r[0] != 0 && (r[5] != 0 || r[6] != 0) {
                down += 1;
                Finger {
                    status: r[0],
                    x: u16::from_le_bytes([r[1], r[2]]),
                    y: u16::from_le_bytes([r[3], r[4]]),
                    wx: r[5],
                    wy: r[6],
                }
            } else {
                Finger::default()
            };
        }
        Ok(down)
    }
}
