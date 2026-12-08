//! Driver for the Samsung UART, polled.
//!
//! The console's clocks, pins, line settings and baud rate are inherited from the bootloader.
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
const UTRSTAT: usize = 0x10;
const UERSTAT: usize = 0x14;
const UFSTAT: usize = 0x18;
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
