//! Driver for the Samsung UART, polled.
//!
//! The console's clocks, pins, line settings and baud rate are inherited from the bootloader.
//! Another UART is set up here ([`Uart::clock_from_crystal`], [`Uart::configure`]): 8N1, the
//! FIFOs on, the baud rate from the crystal, hardware flow control if asked for.
//! The FIFO may be on or off: each status check follows the current `UFCON` setting.
//!
//! Register offsets and bits are those of the vendor kernel's
//! `arch/arm/plat-samsung/include/plat/regs-serial.h` (the Exynos layout, `S5PV210_UFSTAT_*`),
//! the same block as on the Exynos 4.

use core::fmt;

use crate::{mmio, soc};

const ULCON: usize = 0x00;
const UCON: usize = 0x04;
const UFCON: usize = 0x08;
/// `S3C2410_UMCON`: auto flow control, the RTS line.
const UMCON: usize = 0x0C;
const UTRSTAT: usize = 0x10;
const UERSTAT: usize = 0x14;
const UFSTAT: usize = 0x18;
/// `S3C2410_UMSTAT`: the CTS line.
const UMSTAT: usize = 0x1C;
/// Byte access, as `samsung.c` `wr_regb` does.
const UTXH: usize = 0x20;
/// Byte access, as `samsung.c` `rd_regb` does.
const URXH: usize = 0x24;
const UBRDIV: usize = 0x28;
/// `S3C2443_DIVSLOT`, which is `UFRACVAL` on the Exynos.
const UFRACVAL: usize = 0x2C;
/// `S3C64XX_UINTP`: pending interrupts, cleared by writing 1.
const UINTP: usize = 0x30;
/// `S3C64XX_UINTM`: a set bit masks that interrupt.
const UINTM: usize = 0x38;

/// `S3C2410_UFCON_FIFOMODE`.
const UFCON_FIFO_ENABLE: u32 = 1 << 0;
/// `S3C2410_UFCON_RESETRX` | `RESETTX`: empty both FIFOs (the bits clear themselves).
const UFCON_RESET_BOTH: u32 = 3 << 1;
/// `S5PV210_UFCON_RXTRIG4` | `TXTRIG4`, the board's `SMDK5410_UFCON_DEFAULT`.
const UFCON_TRIGGERS_4: u32 = (1 << 4) | (1 << 8);
/// `S3C2410_LCON_CS8`, no parity, one stop bit.
const ULCON_8N1: u32 = 3;
/// `UCON`: the transmitter's output fed back to the receiver, `S3C2443_UCON_LOOPBACK`.
const UCON_LOOPBACK: u32 = 1 << 5;
/// `S3C2410_UMCOM_AFC`: RTS and CTS run by the hardware.
const UMCON_AFC: u32 = 1 << 4;
/// `UMCON[7:5]`, the receive FIFO level at which RTS goes inactive under auto flow control:
/// 0 is the FIFO's size less one, each step down an eighth less (`S3C2412_UMCON_AFC_63`..`_8`
/// for a 64-byte FIFO).
const UMCON_RTS_TRIGGER_SHIFT: u32 = 5;
/// `S3C2410_UMSTAT_CTS`: CTS is active.
const UMSTAT_CTS: u32 = 1 << 0;

/// `CLKSRC_PERIC0` (CMU + 0x10250): UART n's source in bits `4n..4n+3`, 0 the crystal
/// (`clock-exynos5410.c` `exynos5_clksrcs`, `exynos5_clkset_group_list[0]`).
const CLKSRC_PERIC0: usize = soc::CMU_BASE + 0x1_0250;
/// `CLKSRC_MASK_PERIC0` (+0x10350): bit `4n` lets UART n's source through.
const CLKSRC_MASK_PERIC0: usize = soc::CMU_BASE + 0x1_0350;
/// `CLKDIV_PERIC0` (+0x10558): UART n's divider less one in bits `4n..4n+3`.
const CLKDIV_PERIC0: usize = soc::CMU_BASE + 0x1_0558;
/// `CLKGATE_IP_PERIC` (+0x10950): bit n, UART n's bus clock (`exynos5_init_clocks`, "uart").
const CLKGATE_IP_PERIC: usize = soc::CMU_BASE + 0x1_0950;
/// `S3C2410_UTRSTAT_RXDR`.
const UTRSTAT_RX_READY: u32 = 1 << 0;
/// `S3C2410_UTRSTAT_TXFE`.
const UTRSTAT_TX_BUFFER_EMPTY: u32 = 1 << 1;
/// `S3C2410_UTRSTAT_TXE`: holding buffer and shifter both empty.
const UTRSTAT_TX_EMPTY: u32 = 1 << 2;
/// `S5PV210_UFSTAT_RXMASK`.
const UFSTAT_RX_COUNT: u32 = 0xFF;
/// `S5PV210_UFSTAT_RXFULL`.
const UFSTAT_RX_FULL: u32 = 1 << 8;
/// `S5PV210_UFSTAT_TXFULL`.
const UFSTAT_TX_FULL: u32 = 1 << 24;
/// All four interrupt bits of `UINTP` and `UINTM`: receive, error, transmit, modem.
const INT_ALL: u32 = 0xF;
/// The receive bit of `UINTP` and `UINTM`.
const INT_RX: u32 = 1 << 0;
/// The transmit bit of `UINTP` and `UINTM`.
const INT_TX: u32 = 1 << 2;
/// `UCON`: transmit in interrupt (or polling) mode, `S3C2410_UCON_TXIRQMODE`.
const UCON_TX_IRQ_MODE: u32 = 1 << 2;
/// `UCON`: the transmit interrupt is a level, `S3C2410_UCON_TXILEVEL`.
const UCON_TX_LEVEL: u32 = 1 << 9;
/// `UCON`: receive in interrupt (or polling) mode, `S3C2410_UCON_RXIRQMODE`.
const UCON_RX_IRQ_MODE: u32 = 1 << 0;
/// `UCON`: interrupt when bytes sit in the FIFO below its trigger level for a while,
/// `S3C2410_UCON_RXFIFO_TOI`.
const UCON_RX_TIMEOUT: u32 = 1 << 7;
/// `UCON`: the receive interrupt is a level, not a pulse, `S3C2410_UCON_RXILEVEL` (the GIC
/// treats SPIs as levels).
const UCON_RX_LEVEL: u32 = 1 << 8;

/// One of the four UART blocks of the SoC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum UartId {
    /// UART0.
    Uart0 = 0,
    /// UART1.
    Uart1 = 1,
    /// UART2, the phone's debug console (through the USB switch, with a UART jig).
    Uart2 = 2,
    /// UART3.
    Uart3 = 3,
}

impl UartId {
    /// Physical base address of this UART's registers.
    pub const fn base(self) -> usize {
        soc::UART_BASES[self as usize]
    }

    /// The GIC interrupt ID: [`soc::UART0_IRQ`] onwards.
    pub const fn irq(self) -> u16 {
        soc::UART0_IRQ + self as u16
    }

    /// Converts a raw index, returning `None` when it is out of range.
    pub const fn from_index(index: u8) -> Option<Self> {
        match index {
            0 => Some(Self::Uart0),
            1 => Some(Self::Uart1),
            2 => Some(Self::Uart2),
            3 => Some(Self::Uart3),
            _ => None,
        }
    }
}

/// The divisors for `baud` from a `clock_hz` serial clock, as the kernel works them out
/// (`samsung.c` `s3c24xx_serial_getclk`, `set_termios`: the clock over the baud rate in
/// sixteenths of a bit, `UBRDIV` its whole bits less one, `UFRACVAL` the sixteenths), and the
/// rate they give. `None` if the clock is too slow for it.
pub const fn divisors(clock_hz: u32, baud: u32) -> Option<(u32, u32, u32)> {
    if baud == 0 {
        return None;
    }
    let sixteenths = (clock_hz + baud / 2) / baud;
    if sixteenths < 16 {
        return None;
    }
    Some((sixteenths / 16 - 1, sixteenths % 16, clock_hz / sixteenths))
}

/// Raw line configuration registers, as left behind by the bootloader.
#[derive(Clone, Copy, Debug)]
pub struct UartConfig {
    /// Line control: word length, parity, stop bits.
    pub ulcon: u32,
    /// Control: TX/RX modes and clock selection.
    pub ucon: u32,
    /// FIFO control.
    pub ufcon: u32,
    /// Integer part of the baud divisor.
    pub ubrdiv: u32,
    /// Fractional part of the baud divisor.
    pub ufracval: u32,
}

/// Handle to one UART.
///
/// A handle holds no state, so several may refer to the same UART. Concurrent users can only
/// interleave their bytes.
#[derive(Clone, Copy, Debug)]
pub struct Uart {
    id: UartId,
}

impl Uart {
    /// Creates a handle. Accesses are valid only once the UART is clocked, which the
    /// bootloader has done for its console UART.
    pub const fn new(id: UartId) -> Self {
        Self { id }
    }

    /// The UART this handle refers to.
    pub const fn id(&self) -> UartId {
        self.id
    }

    fn reg(&self, offset: usize) -> usize {
        self.id.base() + offset
    }

    fn fifo_enabled(&self) -> bool {
        mmio::read(self.reg(UFCON)) & UFCON_FIFO_ENABLE != 0
    }

    /// Returns whether [`try_write_byte`](Self::try_write_byte) would accept a byte.
    pub fn tx_ready(&self) -> bool {
        if self.fifo_enabled() {
            mmio::read(self.reg(UFSTAT)) & UFSTAT_TX_FULL == 0
        } else {
            mmio::read(self.reg(UTRSTAT)) & UTRSTAT_TX_BUFFER_EMPTY != 0
        }
    }

    /// Returns whether [`try_read_byte`](Self::try_read_byte) would return a byte.
    pub fn rx_ready(&self) -> bool {
        if self.fifo_enabled() {
            let ufstat = mmio::read(self.reg(UFSTAT));
            ufstat & UFSTAT_RX_COUNT != 0 || ufstat & UFSTAT_RX_FULL != 0
        } else {
            mmio::read(self.reg(UTRSTAT)) & UTRSTAT_RX_READY != 0
        }
    }

    /// Sends `byte` if there is room, returning whether it was accepted.
    pub fn try_write_byte(&self, byte: u8) -> bool {
        let ready = self.tx_ready();
        if ready {
            mmio::write8(self.reg(UTXH), byte);
        }
        ready
    }

    /// Sends `byte`, waiting for room. No newline translation is applied.
    pub fn write_byte(&self, byte: u8) {
        while !self.try_write_byte(byte) {
            core::hint::spin_loop();
        }
    }

    /// Sends `bytes` as they are.
    pub fn write_bytes(&self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_byte(byte);
        }
    }

    /// Returns a received byte, if any.
    pub fn try_read_byte(&self) -> Option<u8> {
        self.rx_ready().then(|| mmio::read8(self.reg(URXH)))
    }

    /// Waits for a received byte.
    pub fn read_byte(&self) -> u8 {
        loop {
            if let Some(byte) = self.try_read_byte() {
                return byte;
            }
            core::hint::spin_loop();
        }
    }

    /// Waits until every queued byte has left the shift register.
    pub fn flush(&self) {
        while mmio::read(self.reg(UTRSTAT)) & UTRSTAT_TX_EMPTY == 0 {
            core::hint::spin_loop();
        }
    }

    /// Masks every interrupt of this UART and clears what was pending. A polled program needs
    /// nothing else; one that enables the GIC should do this first, since the bootloader may
    /// leave them unmasked.
    pub fn mask_interrupts(&self) {
        mmio::write(self.reg(UINTM), INT_ALL);
        mmio::write(self.reg(UINTP), INT_ALL);
    }

    /// Raises the receive interrupt while bytes wait: at the FIFO's trigger level, or after a
    /// short timeout for fewer (`UCON` level interrupt, receive timeout; `UINTM` receive
    /// unmasked; the kernel's `S3C2410_UCON_DEFAULT`). The other interrupts stay masked.
    pub fn enable_rx_interrupt(&self) {
        mmio::modify(self.reg(UCON), 0, UCON_RX_IRQ_MODE | UCON_RX_TIMEOUT | UCON_RX_LEVEL);
        mmio::write(self.reg(UINTM), INT_ALL & !INT_RX);
        mmio::write(self.reg(UINTP), INT_ALL);
    }

    /// Makes the transmit interrupt a level, in interrupt mode (`S3C2410_UCON_DEFAULT`'s TX
    /// bits): pending while the transmit FIFO holds no more than its trigger level (`UFCON`
    /// bits 10:8). Its mask is left as it is.
    pub fn set_tx_level_interrupt(&self) {
        mmio::modify(self.reg(UCON), 0, UCON_TX_IRQ_MODE | UCON_TX_LEVEL);
    }

    /// Unmasks or masks the transmit interrupt, leaving the others: unmasked with nothing to
    /// send, it comes back after every return.
    pub fn set_tx_interrupt(&self, on: bool) {
        let mask = mmio::read(self.reg(UINTM));
        mmio::write(self.reg(UINTM), if on { mask & !INT_TX } else { mask | INT_TX });
    }

    /// Whether the transmit interrupt is pending.
    pub fn tx_interrupt_pending(&self) -> bool {
        mmio::read(self.reg(UINTP)) & INT_TX != 0
    }

    /// Clears a pending transmit interrupt, after filling the FIFO: with the FIFO still low it
    /// becomes pending again.
    pub fn clear_tx_interrupt(&self) {
        mmio::write(self.reg(UINTP), INT_TX);
    }

    /// Clears the receive interrupt. Read the bytes first: it is raised again while they wait.
    pub fn clear_rx_interrupt(&self) {
        mmio::write(self.reg(UINTP), INT_RX);
    }

    /// The receive errors since the last call, as `UERSTAT` bits: 0 overrun, 1 parity, 2 frame,
    /// 3 break. Reading clears them.
    pub fn take_errors(&self) -> u32 {
        mmio::read(self.reg(UERSTAT)) & 0xF
    }

    /// Clocks this UART from the crystal, [`soc::FIN_HZ`], undivided, and opens its bus clock's
    /// gate; returns the serial clock's rate. Not for the console's UART, whose clock the
    /// bootloader set and whose divisors match it.
    pub fn clock_from_crystal(&self) -> u32 {
        let n = self.id as u32;
        mmio::modify(CLKSRC_PERIC0, 0xF << (4 * n), 0);
        mmio::modify(CLKDIV_PERIC0, 0xF << (4 * n), 0);
        mmio::modify(CLKSRC_MASK_PERIC0, 0, 1 << (4 * n));
        mmio::modify(CLKGATE_IP_PERIC, 0, 1 << n);
        soc::FIN_HZ
    }

    /// The serial clock's source field, divider field, source mask bit and gate bit for this
    /// UART, as set.
    pub fn clock_bits(&self) -> (u32, u32, bool, bool) {
        let n = self.id as u32;
        (
            (mmio::read(CLKSRC_PERIC0) >> (4 * n)) & 0xF,
            (mmio::read(CLKDIV_PERIC0) >> (4 * n)) & 0xF,
            mmio::read(CLKSRC_MASK_PERIC0) & (1 << (4 * n)) != 0,
            mmio::read(CLKGATE_IP_PERIC) & (1 << n) != 0,
        )
    }

    /// Sets the line up as the board's kernel does (`universal5410_uartcfgs`, `set_termios`):
    /// 8N1, `UCON` as its `SMDK5410_UCON_DEFAULT` with every interrupt masked (polled), the
    /// FIFOs on and emptied, `baud` from `clock_hz`, auto flow control if
    /// `flow_control` (RTS inactive from three quarters of the receive FIFO). Returns the
    /// baud rate the divisors give, or `None`, changing nothing, if the clock is too slow.
    pub fn configure(&self, clock_hz: u32, baud: u32, flow_control: bool) -> Option<u32> {
        let (ubrdiv, ufracval, actual) = divisors(clock_hz, baud)?;
        self.mask_interrupts();
        mmio::write(self.reg(ULCON), ULCON_8N1);
        mmio::write(
            self.reg(UCON),
            UCON_RX_IRQ_MODE | UCON_TX_IRQ_MODE | UCON_RX_TIMEOUT | UCON_RX_LEVEL | UCON_TX_LEVEL,
        );
        mmio::write(self.reg(UBRDIV), ubrdiv);
        mmio::write(self.reg(UFRACVAL), ufracval);
        mmio::write(self.reg(UFCON), UFCON_FIFO_ENABLE | UFCON_TRIGGERS_4 | UFCON_RESET_BOTH);
        self.set_flow_control(flow_control);
        let _ = self.take_errors();
        Some(actual)
    }

    /// Changes the baud rate only, after the bytes queued have left; returns the rate the
    /// divisors give, or `None`, changing nothing, if the clock is too slow.
    pub fn set_baud(&self, clock_hz: u32, baud: u32) -> Option<u32> {
        let (ubrdiv, ufracval, actual) = divisors(clock_hz, baud)?;
        self.flush();
        mmio::write(self.reg(UBRDIV), ubrdiv);
        mmio::write(self.reg(UFRACVAL), ufracval);
        Some(actual)
    }

    /// Hardware flow control on (RTS and CTS run by the UART, RTS inactive from level 2 of
    /// `UMCON[7:5]`, three quarters of the receive FIFO) or off (RTS held active).
    pub fn set_flow_control(&self, on: bool) {
        let umcon = if on { UMCON_AFC | (2 << UMCON_RTS_TRIGGER_SHIFT) } else { 1 };
        mmio::write(self.reg(UMCON), umcon);
    }

    /// Whether the peer's CTS is active (it will take bytes).
    pub fn cts(&self) -> bool {
        mmio::read(self.reg(UMSTAT)) & UMSTAT_CTS != 0
    }

    /// The transmitter fed back to the receiver inside the UART, or not: a test of the block,
    /// its clock and divisors without the line.
    pub fn set_loopback(&self, on: bool) {
        mmio::modify(self.reg(UCON), UCON_LOOPBACK, if on { UCON_LOOPBACK } else { 0 });
    }

    /// Empties both FIFOs.
    pub fn reset_fifos(&self) {
        mmio::modify(self.reg(UFCON), 0, UFCON_RESET_BOTH);
        while mmio::read(self.reg(UFCON)) & UFCON_RESET_BOTH != 0 {
            core::hint::spin_loop();
        }
    }

    /// Reads what has arrived into `buffer`, without waiting; returns how many bytes.
    pub fn read_available(&self, buffer: &mut [u8]) -> usize {
        let mut count = 0;
        while count < buffer.len() {
            match self.try_read_byte() {
                Some(byte) => {
                    buffer[count] = byte;
                    count += 1;
                }
                None => break,
            }
        }
        count
    }

    /// `UMCON` and `UMSTAT` as read.
    pub fn modem_registers(&self) -> (u32, u32) {
        (mmio::read(self.reg(UMCON)), mmio::read(self.reg(UMSTAT)))
    }

    /// Reads the line configuration inherited from the bootloader.
    pub fn config(&self) -> UartConfig {
        UartConfig {
            ulcon: mmio::read(self.reg(ULCON)),
            ucon: mmio::read(self.reg(UCON)),
            ufcon: mmio::read(self.reg(UFCON)),
            ubrdiv: mmio::read(self.reg(UBRDIV)),
            ufracval: mmio::read(self.reg(UFRACVAL)),
        }
    }
}

/// Writes text, translating `\n` to `\r\n`.
impl fmt::Write for Uart {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        for byte in text.bytes() {
            if byte == b'\n' {
                self.write_byte(b'\r');
            }
            self.write_byte(byte);
        }
        Ok(())
    }
}
