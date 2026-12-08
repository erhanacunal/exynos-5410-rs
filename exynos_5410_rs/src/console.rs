//! Global text console behind [`print!`](crate::print) and [`println!`](crate::println).
//!
//! Defaults to [`soc::DEFAULT_CONSOLE_UART`]; [`set_uart`] selects another one. Output is
//! polled until [`buffer_console`]: each byte takes 87 µs at 115200 baud, so a line of 100
//! characters holds its core for almost 9 ms.
//!
//! # Locking
//!
//! Until [`smp`](crate::smp) starts a second core there is no lock and no exclusive access,
//! because with the MMU off all memory is Strongly-ordered and `LDREX`/`STREX` cannot be
//! relied on there. Output from an exception handler can then land between the bytes of an
//! interrupted `print!`, which garbles text but is otherwise harmless.
//!
//! Afterwards every `print!` is atomic against other cores, and IRQs stay masked on the
//! printing core. A core that faults while printing still gets its report out, because the
//! lock is re-entrant, but it then halts owning the lock and blocks all output.
//!
//! # Buffered output
//!
//! After [`buffer_console`], `print!` puts what does not fit in the UART's FIFO into a ring
//! of [`TX_RING_BYTES`] and returns, and the UART's transmit interrupt, on the core that
//! called it, moves the ring into the FIFO as it empties. Output keeps its order.
//!
//! - **Full ring:** the printing core sends the oldest bytes itself, polled, until the rest
//!   fits. So a print never loses anything, and still works with IRQs masked, but then takes
//!   as long as a polled one.
//! - **Halting:** bytes still in the ring are lost if nothing sends them. [`flush`] sends them
//!   polled; the panic handler, the exception handlers, suspend and the PMU's restart and
//!   power off call it.

use core::cell::UnsafeCell;
use core::fmt::{self, Write};
use core::hint;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use crate::drivers::uart::{Uart, UartId};
use crate::{cpu, soc};

// Plain load and store only: see the module documentation.
static CONSOLE_UART: AtomicU8 = AtomicU8::new(soc::DEFAULT_CONSOLE_UART as u8);

static LOCKING: AtomicBool = AtomicBool::new(false);

/// Value of [`OWNER`] when free. A core stores its number plus one.
const NO_OWNER: u32 = 0;
static OWNER: AtomicU32 = AtomicU32::new(NO_OWNER);

/// Turns on the lock for good. Requires the MMU on, from this core on.
pub(crate) fn enable_locking() {
    LOCKING.store(true, Ordering::Release);
}

/// Selects the UART used by the console from now on.
pub fn set_uart(id: UartId) {
    CONSOLE_UART.store(id as u8, Ordering::Relaxed);
}

/// Returns the UART the console currently writes to.
pub fn uart() -> Uart {
    let index = CONSOLE_UART.load(Ordering::Relaxed);
    Uart::new(UartId::from_index(index).unwrap_or(soc::DEFAULT_CONSOLE_UART))
}

/// Sends what the ring holds, polled, then waits until everything printed has left the
/// UART.
pub fn flush() {
    let uart = uart();
    if BUFFERED.load(Ordering::Acquire) {
        let mut locked = Locked::take();
        let ring = locked.ring();
        while let Some(byte) = ring.pop() {
            uart.write_byte(byte);
        }
        uart.set_tx_interrupt(false);
    }
    uart.flush();
}

/// Makes the console buffered (module documentation), its transmit interrupt on this core
/// (the GIC set up, the MMU on, IRQs this core's to take). Its receive side stays polled.
pub fn buffer_console() {
    let uart = uart();
    // (polled output before this may still be in the FIFO: its interrupt starts masked)
    uart.mask_interrupts();
    uart.set_tx_level_interrupt();
    enable_locking();
    BUFFERED.store(true, Ordering::Release);
    crate::irq::register(uart.id().irq(), on_interrupt);
}

/// The console UART's interrupt: its FIFO filled from the ring, the interrupt masked once
/// the ring is empty.
fn on_interrupt(_: u16) {
    let uart = uart();
    if !uart.tx_interrupt_pending() {
        return;
    }
    let mut locked = Locked::take();
    let ring = locked.ring();
    ring.send(uart);
    if ring.len == 0 {
        uart.set_tx_interrupt(false);
    }
    uart.clear_tx_interrupt();
}

/// Bytes the buffered console holds for the transmit interrupt.
pub const TX_RING_BYTES: usize = 16 * 1024;

static BUFFERED: AtomicBool = AtomicBool::new(false);

struct Ring {
    bytes: [u8; TX_RING_BYTES],
    /// Where the oldest byte is.
    head: usize,
    len: usize,
}

impl Ring {
    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let byte = self.bytes[self.head];
        self.head = (self.head + 1) % TX_RING_BYTES;
        self.len -= 1;
        Some(byte)
    }

    fn push(&mut self, byte: u8) {
        self.bytes[(self.head + self.len) % TX_RING_BYTES] = byte;
        self.len += 1;
    }

    /// Moves bytes into the FIFO while it has room.
    fn send(&mut self, uart: Uart) {
        while self.len > 0 && uart.try_write_byte(self.bytes[self.head]) {
            self.pop();
        }
    }
}

struct RingCell(UnsafeCell<Ring>);

// SAFETY: reached only through `Locked::ring`.
unsafe impl Sync for RingCell {}

static RING: RingCell = RingCell(UnsafeCell::new(Ring { bytes: [0; TX_RING_BYTES], head: 0, len: 0 }));

/// Writes through the ring.
struct Buffered<'a> {
    uart: Uart,
    ring: &'a mut Ring,
}

impl Buffered<'_> {
    fn put(&mut self, byte: u8) {
        // nothing waits before it: straight into the FIFO if it has room
        if self.ring.len == 0 && self.uart.try_write_byte(byte) {
            return;
        }
        if self.ring.len == TX_RING_BYTES {
            // the interrupt may be another core's to take, or masked: the oldest sent here
            self.ring.send(self.uart);
            while self.ring.len == TX_RING_BYTES {
                if let Some(oldest) = self.ring.pop() {
                    self.uart.write_byte(oldest);
                }
            }
        }
        self.ring.push(byte);
    }
}

impl Write for Buffered<'_> {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        for byte in text.bytes() {
            if byte == b'\n' {
                self.put(b'\r');
            }
            self.put(byte);
        }
        Ok(())
    }
}

/// IRQs masked on this core and the print lock held, until it is dropped.
struct Locked {
    irq_was_masked: bool,
    reentered: bool,
}

impl Locked {
    fn take() -> Self {
        let irq_was_masked = cpu::mask_irq();
        let me = cpu::id() as u32 + 1;
        let reentered = OWNER.load(Ordering::Relaxed) == me;
        if !reentered {
            while OWNER
                .compare_exchange_weak(NO_OWNER, me, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
            {
                hint::spin_loop();
            }
        }
        Self { irq_was_masked, reentered }
    }

    /// The ring: only the holder of the lock reaches it.
    fn ring(&mut self) -> &mut Ring {
        // SAFETY: the print lock is held and IRQs are masked on this core, so nothing else
        // reaches the ring until `self` is dropped, and `&mut self` keeps this the only
        // reference meanwhile. A re-entered `Locked` belongs to an exception taken on this
        // core while it printed; it only ever adds bytes after the ones there.
        unsafe { &mut *RING.0.get() }
    }
}

impl Drop for Locked {
    fn drop(&mut self) {
        if !self.reentered {
            OWNER.store(NO_OWNER, Ordering::Release);
        }
        cpu::restore_irq(self.irq_was_masked);
    }
}

#[doc(hidden)]
pub fn _print(args: fmt::Arguments<'_>) {
    // `Uart::write_str` never fails.
    if !LOCKING.load(Ordering::Acquire) {
        let _ = uart().write_fmt(args);
        return;
    }
    let mut locked = Locked::take();
    if BUFFERED.load(Ordering::Acquire) {
        let uart = uart();
        let mut writer = Buffered { uart, ring: locked.ring() };
        let _ = writer.write_fmt(args);
        if writer.ring.len > 0 {
            uart.set_tx_interrupt(true);
        }
    } else {
        let _ = uart().write_fmt(args);
    }
    drop(locked);
}

/// Prints to the console.
#[macro_export]
macro_rules! print {
    ($($arg:tt)*) => {
        $crate::console::_print(::core::format_args!($($arg)*))
    };
}

/// Prints to the console, followed by a newline.
#[macro_export]
macro_rules! println {
    () => {
        $crate::print!("\n")
    };
    ($($arg:tt)*) => {
        $crate::console::_print(::core::format_args!("{}\n", ::core::format_args!($($arg)*)))
    };
}
