//! External interrupts from GPIO pins: the wake-up ones of GPX0-GPX3 ([`Eint`]) and the
//! grouped ones of the other banks ([`GroupInt`]).
//!
//! **Wake-up interrupts**, EINT0-31 on GPX0-GPX3 (vendor kernel `mach-exynos/common.c`,
//! `exynos_irq_eint_*`, `regs-gpio.h:19-23`; the base is the "right top" GPIO block on this
//! SoC): per bank of eight, `EXT_INT_CON` at +0xE00 (4 bits per pin, 3 used: the
//! [`Trigger`]), `EXT_INT_MASK` at +0xF00 (1 masks), `EXT_INT_PEND` at +0xF40 (1 pending,
//! cleared by writing 1), the bank's index times 4 apart. The pin's function is 0xF. EINT0-15
//! (GPX0, GPX1) each reach the GIC through a combiner group (`irqs.h:434-463`); EINT16-31
//! (GPX2, GPX3) share SPI 32 (`EXYNOS_IRQ_EINT16_31`), told apart by the pending registers.
//!
//! **Grouped interrupts** of the other banks (`plat-s5p/irq-gpioint.c`): each bank with
//! interrupts is a group of its GPIO block, with `CON` at +0x700, `MASK` at +0x900, `PEND` at
//! +0xA00, the group's index in the block times 4 apart, same bit layouts. Each block has one
//! SPI (`irqs.h:225-232`): "left bottom" 46, "right top" 45, "C2C" 50, "audio" 47. A bank's
//! group follows `exynos5410_gpios_*` order with GPC1-3 and GPD1 out of sequence
//! (`gpio-samsung.c:3866-3886`); the drivers using one name it.

use crate::drivers::combiner;
use crate::drivers::gpio::{Pin, Pull};
use crate::{mmio, soc};

/// What raises the interrupt (`S5P_IRQ_TYPE_*`, `plat/irqs.h:75-79`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Trigger {
    /// While low.
    LevelLow = 0,
    /// While high.
    LevelHigh = 1,
    /// On a falling edge.
    FallingEdge = 2,
    /// On a rising edge.
    RisingEdge = 3,
    /// On both edges.
    BothEdges = 4,
}

/// The pin function that routes a pin to its interrupt.
const FUNCTION_EINT: u32 = 0xF;

/// The registers of one pin's interrupt: `CON`, `MASK`, `PEND` addresses and the bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Registers {
    con: usize,
    mask: usize,
    pend: usize,
    bit: u8,
}

impl Registers {
    fn configure(&self, pin: Pin, trigger: Trigger, pull: Pull) {
        let shift = self.bit as u32 * 4;
        mmio::modify(self.con, 0x7 << shift, (trigger as u32) << shift);
        pin.set_function(FUNCTION_EINT, pull);
        self.clear();
    }

    fn trigger(&self) -> u32 {
        (mmio::read(self.con) >> (self.bit as u32 * 4)) & 0x7
    }

    fn set_trigger(&self, trigger: u32) {
        mmio::modify(self.con, 0x7 << (self.bit as u32 * 4), (trigger & 0x7) << (self.bit as u32 * 4));
    }

    fn mask(&self) {
        mmio::modify(self.mask, 0, 1 << self.bit);
    }

    fn unmask(&self) {
        mmio::modify(self.mask, 1 << self.bit, 0);
    }

    fn is_masked(&self) -> bool {
        mmio::read(self.mask) & (1 << self.bit) != 0
    }

    fn is_pending(&self) -> bool {
        mmio::read(self.pend) & (1 << self.bit) != 0
    }

    fn clear(&self) {
        mmio::write(self.pend, 1 << self.bit);
    }
}

/// A wake-up interrupt, EINT0-31: pin `n % 8` of GPX`n / 8`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Eint {
    pin: Pin,
    number: u8,
}

/// `EXYNOS5_IRQ_EINT0`..`15`: the combiner group and source of each (`irqs.h:434-463`).
const EINT0_15: [(u8, u8); 16] = [
    (23, 0),
    (24, 0),
    (25, 0),
    (25, 1),
    (26, 0),
    (26, 1),
    (27, 0),
    (27, 1),
    (28, 0),
    (28, 1),
    (29, 0),
    (29, 1),
    (30, 0),
    (30, 1),
    (31, 0),
    (31, 1),
];

/// GIC interrupt ID of EINT16-31 (`EXYNOS_IRQ_EINT16_31`, SPI 32).
pub const EINT16_31_IRQ: u16 = 32 + 32;

impl Eint {
    /// Sets the trigger bits alone, as [`trigger`](Self::trigger) reads them.
    pub(crate) fn set_trigger(&self, trigger: u32) {
        self.registers().set_trigger(trigger);
    }

    /// The interrupt of `pin`.
    ///
    /// # Panics
    ///
    /// If `pin` is not in GPX0-GPX3.
    pub const fn of(pin: Pin) -> Self {
        let base = pin.bank().base();
        assert!(base >= soc::GPX0_BASE && base < soc::GPX0_BASE + 0x80 && (base - soc::GPX0_BASE).is_multiple_of(0x20));
        let bank = (base - soc::GPX0_BASE) / 0x20;
        Self { pin, number: (bank * 8) as u8 + pin.number() }
    }

    /// Its number, 0 to 31.
    pub const fn number(&self) -> u8 {
        self.number
    }

    /// Its pin.
    pub const fn pin(&self) -> Pin {
        self.pin
    }

    /// The GIC interrupt ID it arrives on: its combiner group's for EINT0-15, shared SPI 32
    /// for EINT16-31.
    pub const fn gic_irq(&self) -> u16 {
        if self.number < 16 { combiner::gic_irq(EINT0_15[self.number as usize].0) } else { EINT16_31_IRQ }
    }

    fn registers(&self) -> Registers {
        let bank = self.number as usize / 8;
        Registers {
            con: soc::GPIO_RT_BASE + 0xE00 + bank * 4,
            mask: soc::GPIO_RT_BASE + 0xF00 + bank * 4,
            pend: soc::GPIO_RT_BASE + 0xF40 + bank * 4,
            bit: self.number % 8,
        }
    }

    /// Sets the trigger and the pull, gives the pin to the interrupt (function 0xF) and clears
    /// what was pending. It stays masked: [`unmask`](Self::unmask). Also lets its combiner
    /// source through, for EINT0-15.
    pub fn configure(&self, trigger: Trigger, pull: Pull) {
        self.mask();
        self.registers().configure(self.pin, trigger, pull);
        if self.number < 16 {
            let (group, source) = EINT0_15[self.number as usize];
            combiner::enable(group, source);
        }
    }

    /// The trigger bits as set (see [`Trigger`]).
    pub fn trigger(&self) -> u32 {
        self.registers().trigger()
    }

    /// Stops it reaching the GIC.
    pub fn mask(&self) {
        self.registers().mask();
    }

    /// Lets it reach the GIC.
    pub fn unmask(&self) {
        self.registers().unmask();
    }

    /// Whether it is masked.
    pub fn is_masked(&self) -> bool {
        self.registers().is_masked()
    }

    /// Whether it is pending (masked or not).
    pub fn is_pending(&self) -> bool {
        self.registers().is_pending()
    }

    /// Clears it. For a level trigger, clear the cause first or it is pending again at once.
    pub fn clear(&self) {
        self.registers().clear();
    }
}

/// A grouped GPIO interrupt: a pin of a bank outside GPX.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroupInt {
    pin: Pin,
    group: u8,
}

impl GroupInt {
    /// The interrupt of `pin`, whose bank is group `group` of its GPIO block.
    pub const fn new(pin: Pin, group: u8) -> Self {
        Self { pin, group }
    }

    /// Its pin.
    pub const fn pin(&self) -> Pin {
        self.pin
    }

    fn block(&self) -> usize {
        self.pin.bank().base() & !0xFFF
    }

    /// The GIC interrupt ID of its GPIO block (`EXYNOS5_IRQ_GPIO_LB`, `_RT`, `_C2C`, `GPIO`).
    ///
    /// # Panics
    ///
    /// If the pin is in none of the four blocks.
    pub fn gic_irq(&self) -> u16 {
        32 + match self.block() {
            soc::GPIO_LB_BASE => 46,
            soc::GPIO_RT_BASE => 45,
            0x10D1_0000 => 50,
            0x0386_0000 => 47,
            block => panic!("no GPIO interrupt block at {:#x}", block),
        }
    }

    fn registers(&self) -> Registers {
        let offset = self.group as usize * 4;
        Registers {
            con: self.block() + 0x700 + offset,
            mask: self.block() + 0x900 + offset,
            pend: self.block() + 0xA00 + offset,
            bit: self.pin.number(),
        }
    }

    /// Sets the trigger and the pull, gives the pin to the interrupt (function 0xF) and clears
    /// what was pending. It stays masked: [`unmask`](Self::unmask).
    pub fn configure(&self, trigger: Trigger, pull: Pull) {
        self.mask();
        self.registers().configure(self.pin, trigger, pull);
    }

    /// The trigger bits as set (see [`Trigger`]).
    pub fn trigger(&self) -> u32 {
        self.registers().trigger()
    }

    /// Stops it reaching the GIC.
    pub fn mask(&self) {
        self.registers().mask();
    }

    /// Lets it reach the GIC.
    pub fn unmask(&self) {
        self.registers().unmask();
    }

    /// Whether it is masked.
    pub fn is_masked(&self) -> bool {
        self.registers().is_masked()
    }

    /// Whether it is pending (masked or not).
    pub fn is_pending(&self) -> bool {
        self.registers().is_pending()
    }

    /// Clears it. For a level trigger, clear the cause first or it is pending again at once.
    pub fn clear(&self) {
        self.registers().clear();
    }
}
