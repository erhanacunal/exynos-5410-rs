//! GIC-400 distributor and CPU interface.
//!
//! Offsets are the GICv2 architecture's, as the vendor kernel's
//! `arch/arm/include/asm/hardware/gic.h` names them. The registers of the SGIs and PPIs
//! (IDs 0-31) and the whole CPU interface are banked: each core sees its own at the same
//! address ([`soc::GIC_CPU_BASE`]), so one handle works from any core.
//!
//! The phone runs Linux in the Non-secure world (`CONFIG_ARM_TRUSTZONE=y`), so this sees the
//! Non-secure view: bit 0 of each control register enables the Non-secure (Group 1)
//! interrupts, and they reach the core as IRQ. Interrupts the secure firmware keeps in
//! Group 0 are invisible here.
//!
//! # Concurrency
//!
//! [`init`](Gic::init) runs once, on core 0, before anything else. Configuring SPIs is a
//! read-modify-write on shared registers: do it from one core at a time. Acknowledging,
//! finishing and sending interrupts is safe from all cores at once.

use core::arch::asm;

use crate::{cpu, mmio, soc};

const GICD_CTLR: usize = 0x000;
const GICD_TYPER: usize = 0x004;
const GICD_ISENABLER: usize = 0x100;
const GICD_ICENABLER: usize = 0x180;
const GICD_ISPENDR: usize = 0x200;
const GICD_ICPENDR: usize = 0x280;
const GICD_ISACTIVER: usize = 0x300;
const GICD_IPRIORITYR: usize = 0x400;
const GICD_ITARGETSR: usize = 0x800;
const GICD_ICFGR: usize = 0xC00;
const GICD_SGIR: usize = 0xF00;
const GICD_CPENDSGIR: usize = 0xF10;

const GICC_CTLR: usize = 0x00;
const GICC_PMR: usize = 0x04;
const GICC_IAR: usize = 0x0C;
const GICC_EOIR: usize = 0x10;
const GICC_HPPIR: usize = 0x18;

const ENABLE: u32 = 1;
const IAR_ID_MASK: u32 = 0x3FF;
const SPURIOUS_ID: u16 = 1023;
/// Unmasks every priority numerically below this (`gic.c` `gic_cpu_init`: 0xF0).
const PRIORITY_THRESHOLD: u32 = 0xF0;
/// Default interrupt priority, `gic.c` `gic_dist_init`: 0xA0.
const DEFAULT_PRIORITY: u32 = 0xA0;
const SGIR_TARGET_SHIFT: u32 = 16;
const IAR_SOURCE_SHIFT: u32 = 10;
const SGI_COUNT: u16 = 16;
const FIRST_SPI: u16 = 32;

/// The registers of one core's own: its interface, its SGIs and PPIs.
pub(crate) struct CpuInterface {
    enable: u32,
    priority: [u32; 8],
    config: u32,
    mask: u32,
    control: u32,
}

/// The calling core's GIC CPU interface: 4 × cluster + core (`bL_switch_to`'s
/// `cpuid + ib_cluster * 4`).
pub fn cpu_interface() -> usize {
    4 * cpu::cluster() + cpu::id()
}

/// An interrupt taken from [`Gic::acknowledge`], to be finished with
/// [`Gic::end_of_interrupt`].
#[derive(Debug)]
#[must_use = "an acknowledged interrupt stays active until its end_of_interrupt"]
pub struct AckedIrq {
    raw: u32,
}

impl AckedIrq {
    /// The GIC interrupt ID.
    pub const fn id(&self) -> u16 {
        (self.raw & IAR_ID_MASK) as u16
    }

    /// The core that sent this interrupt, if it is an SGI.
    pub const fn source_cpu(&self) -> Option<usize> {
        if self.id() < SGI_COUNT { Some(((self.raw >> IAR_SOURCE_SHIFT) & 7) as usize) } else { None }
    }
}

/// Handle to the GIC. Holds no state.
#[derive(Clone, Copy, Debug, Default)]
pub struct Gic;

fn dist(offset: usize) -> usize {
    soc::GIC_DIST_BASE + offset
}

fn cpui(offset: usize) -> usize {
    soc::GIC_CPU_BASE + offset
}

fn write_byte_field(address: usize, byte: usize, value: u32) {
    let shift = byte * 8;
    mmio::modify(address, 0xFF << shift, value << shift);
}

impl Gic {
    /// Creates a handle.
    pub const fn new() -> Self {
        Self
    }

    /// Number of interrupt IDs the distributor implements, from `GICD_TYPER`.
    pub fn lines(&self) -> usize {
        ((mmio::read(dist(GICD_TYPER)) & 0x1F) as usize + 1) * 32
    }

    /// Disables every interrupt the bootloader left on and turns the GIC on, for the whole
    /// chip and for this core. Core 0 only, once.
    pub fn init(&self) {
        mmio::write(dist(GICD_CTLR), 0);
        mmio::write(cpui(GICC_CTLR), 0);
        for bank in 0..self.lines() / 32 {
            mmio::write(dist(GICD_ICENABLER + 4 * bank), u32::MAX);
            mmio::write(dist(GICD_ICPENDR + 4 * bank), u32::MAX);
        }
        mmio::write(dist(GICD_CTLR), ENABLE);
        self.init_this_cpu();
    }

    /// Turns on this core's CPU interface and clears its banked interrupts. Every secondary
    /// core calls it once; [`init`](Self::init) does it for core 0.
    pub fn init_this_cpu(&self) {
        mmio::write(cpui(GICC_CTLR), 0);
        mmio::write(dist(GICD_ICENABLER), u32::MAX);
        mmio::write(dist(GICD_ICPENDR), u32::MAX);
        for word in 0..4 {
            mmio::write(dist(GICD_CPENDSGIR + 4 * word), u32::MAX);
        }
        mmio::write(cpui(GICC_PMR), PRIORITY_THRESHOLD);
        mmio::write(cpui(GICC_CTLR), ENABLE);
    }

    /// `GICC_HPPIR` as read: the highest pending interrupt for this core's interface.
    pub fn highest_pending_raw(&self) -> u32 {
        mmio::read(cpui(GICC_HPPIR))
    }

    /// `GICC_CTLR` as read.
    pub fn cpu_control(&self) -> u32 {
        mmio::read(cpui(GICC_CTLR))
    }

    /// What the calling core has of its own in the GIC, for [`restore_this_cpu`](Self::restore_this_cpu).
    pub(crate) fn save_this_cpu(&self) -> CpuInterface {
        CpuInterface {
            enable: mmio::read(dist(GICD_ISENABLER)),
            priority: core::array::from_fn(|n| mmio::read(dist(GICD_IPRIORITYR + 4 * n))),
            config: mmio::read(dist(GICD_ICFGR + 4)),
            mask: mmio::read(cpui(GICC_PMR)),
            control: mmio::read(cpui(GICC_CTLR)),
        }
    }

    /// Puts it back after the core was off. What was pending for this core alone is lost.
    pub(crate) fn restore_this_cpu(&self, saved: &CpuInterface) {
        self.init_this_cpu();
        mmio::write(cpui(GICC_CTLR), 0);
        for (n, &value) in saved.priority.iter().enumerate() {
            mmio::write(dist(GICD_IPRIORITYR + 4 * n), value);
        }
        mmio::write(dist(GICD_ICFGR + 4), saved.config);
        mmio::write(dist(GICD_ISENABLER), saved.enable);
        mmio::write(cpui(GICC_PMR), saved.mask);
        mmio::write(cpui(GICC_CTLR), saved.control);
    }

    /// Turns this core's CPU interface off, so that no interrupt reaches it or wakes it from
    /// `wfi`.
    pub fn disable_this_cpu(&self) {
        mmio::write(cpui(GICC_CTLR), 0);
    }

    /// Enables an interrupt at the default priority. An SPI is routed to the calling core (its
    /// CPU interface: 4 × cluster + core, so an A7 core's after a cluster switch) and
    /// configured as level-sensitive. An SGI or a PPI is enabled for the calling core only.
    pub fn enable(&self, id: u16) {
        let index = id as usize;
        write_byte_field(dist(GICD_IPRIORITYR + index / 4 * 4), index % 4, DEFAULT_PRIORITY);
        if id >= FIRST_SPI {
            write_byte_field(dist(GICD_ITARGETSR + index / 4 * 4), index % 4, 1 << cpu_interface());
            let edge_bit = 1 << (index % 16 * 2 + 1);
            mmio::modify(dist(GICD_ICFGR + index / 16 * 4), edge_bit, 0);
        }
        mmio::write(dist(GICD_ISENABLER + index / 32 * 4), 1 << (index % 32));
    }

    /// Disables an interrupt.
    pub fn disable(&self, id: u16) {
        let index = id as usize;
        mmio::write(dist(GICD_ICENABLER + index / 32 * 4), 1 << (index % 32));
    }

    /// Routes an SPI to the core `target` of the boot cluster.
    pub fn set_target(&self, id: u16, target: usize) {
        assert!(id >= FIRST_SPI && target < soc::CPU_COUNT);
        let index = id as usize;
        write_byte_field(dist(GICD_ITARGETSR + index / 4 * 4), index % 4, 1 << target);
    }

    /// Moves every SPI routed to CPU interface `from` to interface `to` instead
    /// (`gic_migrate_target`). Interfaces are 4 × cluster + core.
    pub fn migrate_targets(&self, from: usize, to: usize) {
        assert!(from < 8 && to < 8);
        for word in FIRST_SPI as usize / 4..self.lines() / 4 {
            let address = dist(GICD_ITARGETSR + 4 * word);
            let value = mmio::read(address);
            let mut moved = value;
            for byte in 0..4 {
                let shift = 8 * byte;
                if value >> shift & (1 << from) != 0 {
                    moved = (moved & !(1 << (shift + from))) | (1 << (shift + to));
                }
            }
            if moved != value {
                mmio::write(address, moved);
            }
        }
    }

    /// The enable bits of IDs `32 * bank` to `32 * bank + 31`, one bit each.
    pub fn enables(&self, bank: usize) -> u32 {
        mmio::read(dist(GICD_ISENABLER + 4 * bank))
    }

    /// Enables the IDs of `bank` whose bits `mask` sets, leaving the others.
    pub fn enable_mask(&self, bank: usize, mask: u32) {
        mmio::write(dist(GICD_ISENABLER + 4 * bank), mask);
    }

    /// Disables the IDs of `bank` whose bits `mask` sets, leaving the others.
    pub fn disable_mask(&self, bank: usize, mask: u32) {
        mmio::write(dist(GICD_ICENABLER + 4 * bank), mask);
    }

    /// Whether an interrupt is enabled.
    pub fn is_enabled(&self, id: u16) -> bool {
        let index = id as usize;
        mmio::read(dist(GICD_ISENABLER + index / 32 * 4)) & (1 << (index % 32)) != 0
    }

    /// Whether an interrupt is pending and whether it is active, in this core's view.
    pub fn state(&self, id: u16) -> (bool, bool) {
        let index = id as usize;
        let mask = 1 << (index % 32);
        (
            mmio::read(dist(GICD_ISPENDR + index / 32 * 4)) & mask != 0,
            mmio::read(dist(GICD_ISACTIVER + index / 32 * 4)) & mask != 0,
        )
    }

    /// Sends the software interrupt `id`, below 16, to the core `target`.
    pub fn send_sgi(&self, target: usize, id: u16) {
        assert!(id < SGI_COUNT && target < soc::CPU_COUNT);
        // SAFETY: a barrier has no effect other than ordering: earlier writes to normal
        // memory must be visible before the target can react.
        unsafe {
            asm!("dsb", options(nostack, preserves_flags));
        }
        mmio::write(dist(GICD_SGIR), (1 << (SGIR_TARGET_SHIFT + target as u32)) | u32::from(id));
    }

    /// The ID of the highest priority interrupt pending for this core, without taking it.
    pub fn highest_pending(&self) -> Option<u16> {
        let id = (mmio::read(cpui(GICC_HPPIR)) & IAR_ID_MASK) as u16;
        (id != SPURIOUS_ID).then_some(id)
    }

    /// Takes the highest priority pending interrupt, or `None` if the wake-up was spurious.
    pub fn acknowledge(&self) -> Option<AckedIrq> {
        let raw = mmio::read(cpui(GICC_IAR));
        ((raw & IAR_ID_MASK) as u16 != SPURIOUS_ID).then_some(AckedIrq { raw })
    }

    /// Signals that an interrupt is finished. Clear a level-sensitive source first, or the
    /// interrupt fires again immediately.
    pub fn end_of_interrupt(&self, irq: AckedIrq) {
        mmio::write(cpui(GICC_EOIR), irq.raw);
    }
}
