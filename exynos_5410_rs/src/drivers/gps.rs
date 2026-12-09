//! The GPS: a Broadcom BCM47521 on UART1, as the GT-I9500's kernel sets it up
//! (`mach-exynos/sec_gps_bcm47521.c`, `CONFIG_GPS_BCM47521=y` in `ja3g_00_defconfig`) and as
//! the stock `/system/etc/gps.xml` drives it (`PortName="/dev/ttySAC1"`, `BaudRate="921600"`,
//! `GpioNStdbyPath` the power pin, `GpioDelayMs="250"`, `RfType="GL_RF_47521_BRCM_EXT_LNA"`).
//!
//! The lines (`gpio-exynos5410-3g-rev00.h`):
//! - UART1 on GPA0(4..7): RXD, TXD, CTS, RTS, function 2; pulls as the kernel's: RXD and RTS
//!   up, TXD and CTS none. Hardware flow control (`CRTSCTS`).
//! - `GPS_PWR_EN`, GPX1(0): the chip's nSTDBY, an output, low (standby) at boot.
//! - `GPS_HOST_WAKE`, GPX0(6), EINT6: the chip asks for the host (the kernel's
//!   `gps_host_wake_isr`, a rising edge, then the other edge).
//!
//! No regulator of its own: the kernel enables none for it; its 32 kHz sleep clock is the
//! PMIC's, on as for the WiFi.
//!
//! The chip speaks Broadcom's own binary protocol, which the stock `gpsd` (`glgps`) runs; no
//! NMEA of its own, and nothing until spoken to. [`Gps`] powers it, sets the line up, moves
//! bytes, and takes the first step `gpsd` does with the chip's boot ROM ("BRI"): autobaud and
//! the hardware version ([`Gps::hw_version`]). What is known of the rest: `docs/gps.md`.

use crate::drivers::eint::{Eint, Trigger};
use crate::drivers::gpio::{GPA0, GPX0, GPX1, Pin, Pull};
use crate::drivers::mct::Mct;
use crate::drivers::uart::{Uart, UartConfig, UartId};

/// The chip's UART, `ttySAC1`.
pub const UART: UartId = UartId::Uart1;
/// RXD, TXD, CTS, RTS: GPA0(4..7).
pub const UART_PINS: [Pin; 4] = [GPA0.pin(4), GPA0.pin(5), GPA0.pin(6), GPA0.pin(7)];
/// The UART's pin function on GPA0 (`GPIO_GPS_*_AF`).
pub const UART_FUNCTION: u32 = 2;
/// `GPS_PWR_EN`: high runs the chip, low holds it in standby.
pub const PWR_EN: Pin = GPX1.pin(0);
/// `GPS_HOST_WAKE`: the chip's request for the host.
pub const HOST_WAKE: Pin = GPX0.pin(6);
/// `gps.xml`'s `BaudRate`.
pub const BAUD: u32 = 921_600;
/// `gps.xml`'s `GpioDelayMs`: what `glgps` waits after changing the power pin.
pub const POWER_DELAY_MS: u64 = 250;

/// `GlMeSrdAsicinit::Bri_SendAutobaud`: 16 bytes 0x80, from which the boot ROM takes the baud
/// rate.
pub const BRI_AUTOBAUD: [u8; 16] = [0x80; 16];
/// `GlMeSrdAsicinit::Bri_RequestHwVersion`, sent raw.
pub const BRI_HW_VERSION: [u8; 6] = [0xFF, 0x00, 0xFD, 0x00, 0x00, 0xFC];
/// The start of the answer to [`BRI_HW_VERSION`]; the version follows, 4 bytes little-endian,
/// then 0xFC.
pub const BRI_HW_VERSION_ANSWER: [u8; 5] = [0xFE, 0x00, 0xFD, 0x00, 0x00];
/// The GT-I9500's chip answers this (`gpsd` takes 0x30020004 and 0x30020005, and for the
/// latter may use 0x30100005).
pub const HW_VERSION_I9500: u32 = 0x3002_0005;

/// The pins, line and clock as read, to print.
#[derive(Clone, Copy, Debug)]
pub struct State {
    /// Each UART pin's function and pull bits.
    pub uart_pins: [(u32, u32); 4],
    /// `PWR_EN`'s function and level.
    pub pwr_en: (u32, bool),
    /// `HOST_WAKE`'s function and level.
    pub host_wake: (u32, bool),
    /// UART1's serial clock: source, divider, source unmasked, bus gate open.
    pub clock: (u32, u32, bool, bool),
    /// UART1's line registers.
    pub line: UartConfig,
    /// UART1's `UMCON`, `UMSTAT`.
    pub modem: (u32, u32),
}

/// Reads [`State`] without changing anything.
pub fn state() -> State {
    let uart = Uart::new(UART);
    State {
        uart_pins: UART_PINS.map(|pin| (pin.function(), pin.pull_bits())),
        pwr_en: (PWR_EN.function(), PWR_EN.read()),
        host_wake: (HOST_WAKE.function(), HOST_WAKE.read()),
        clock: uart.clock_bits(),
        line: uart.config(),
        modem: uart.modem_registers(),
    }
}

/// The GPS chip and its line.
pub struct Gps {
    uart: Uart,
    clock_hz: u32,
    baud: u32,
}

impl Gps {
    /// Sets everything up as the kernel does at boot, the chip left in standby (`PWR_EN` low):
    /// the UART's pins, its clock (the crystal), 8N1 at [`BAUD`] with flow control, `HOST_WAKE`
    /// an input.
    pub fn init() -> Self {
        let pulls = [Pull::Up, Pull::None, Pull::None, Pull::Up];
        for (pin, pull) in UART_PINS.iter().zip(pulls) {
            pin.set_function(UART_FUNCTION, pull);
        }
        PWR_EN.set_input(Pull::None);
        PWR_EN.set_output(false);
        HOST_WAKE.set_input(Pull::None);
        let uart = Uart::new(UART);
        let clock_hz = uart.clock_from_crystal();
        let baud = uart.configure(clock_hz, BAUD, true).unwrap_or(0);
        Self { uart, clock_hz, baud }
    }

    /// The UART.
    pub fn uart(&self) -> Uart {
        self.uart
    }

    /// The baud rate the divisors give (within 0.2% of the one asked for from 24 MHz).
    pub fn baud(&self) -> u32 {
        self.baud
    }

    /// Another baud rate; returns the one the divisors give, or `None` if out of reach
    /// (above 1.5 Mbaud from the crystal).
    pub fn set_baud(&mut self, baud: u32) -> Option<u32> {
        let actual = self.uart.set_baud(self.clock_hz, baud)?;
        self.baud = actual;
        Some(actual)
    }

    /// Runs the chip (`PWR_EN` high), or holds it in standby. Wait [`POWER_DELAY_MS`] before
    /// talking to it, as `glgps` does.
    pub fn set_power(&self, on: bool) {
        PWR_EN.write(on);
    }

    /// Whether `PWR_EN` is high.
    pub fn is_powered(&self) -> bool {
        PWR_EN.read()
    }

    /// Standby, then running, [`POWER_DELAY_MS`] after each, the FIFOs emptied of what came
    /// meanwhile.
    pub fn restart(&self) {
        let mct = Mct::new();
        self.set_power(false);
        mct.delay_ms(POWER_DELAY_MS);
        self.uart.reset_fifos();
        self.set_power(true);
        mct.delay_ms(POWER_DELAY_MS);
    }

    /// `HOST_WAKE`'s level: high while the chip asks for the host.
    pub fn host_wake(&self) -> bool {
        HOST_WAKE.read()
    }

    /// `HOST_WAKE` as an interrupt on both edges (the kernel's ISR turns its edge each time),
    /// configured and masked: [`Eint::unmask`] it once a handler is registered for
    /// [`Eint::gic_irq`].
    pub fn host_wake_interrupt(&self) -> Eint {
        let eint = Eint::of(HOST_WAKE);
        eint.configure(Trigger::BothEdges, Pull::None);
        eint
    }

    /// Whether the chip's CTS lets us send.
    pub fn cts(&self) -> bool {
        self.uart.cts()
    }

    /// What has arrived, without waiting; returns how many bytes.
    pub fn read(&self, buffer: &mut [u8]) -> usize {
        self.uart.read_available(buffer)
    }

    /// Sends `bytes`, waiting for room (and for CTS, the hardware's).
    pub fn write(&self, bytes: &[u8]) {
        self.uart.write_bytes(bytes);
    }

    /// Sends [`BRI_AUTOBAUD`] and waits until it has left.
    pub fn autobaud(&self) {
        self.write(&BRI_AUTOBAUD);
        self.uart.flush();
    }

    /// Autobaud, then [`BRI_HW_VERSION`]; the version from the answer, or `None` if none came
    /// within `timeout_ms` or it was not one. The chip must be powered and in its boot ROM
    /// (after [`restart`](Self::restart)).
    pub fn hw_version(&self, timeout_ms: u64) -> Option<u32> {
        let mct = Mct::new();
        self.uart.reset_fifos();
        self.autobaud();
        mct.delay_ms(5);
        self.write(&BRI_HW_VERSION);
        let mut answer = [0u8; 10];
        let mut count = 0;
        let begin = mct.micros();
        while count < answer.len() && mct.micros() - begin < timeout_ms * 1000 {
            count += self.read(&mut answer[count..]);
        }
        if count < answer.len() || answer[..5] != BRI_HW_VERSION_ANSWER || answer[9] != 0xFC {
            return None;
        }
        Some(u32::from_le_bytes([answer[5], answer[6], answer[7], answer[8]]))
    }

    /// The receive errors since the last call (`UERSTAT`: 0 overrun, 1 parity, 2 frame,
    /// 3 break).
    pub fn take_errors(&self) -> u32 {
        self.uart.take_errors()
    }
}
