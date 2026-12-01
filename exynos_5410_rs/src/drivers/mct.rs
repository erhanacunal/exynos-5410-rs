//! Multi-core timer: the free-running 64-bit global counter, its comparator 0 ([`Mct`]), and
//! one interval timer per core ([`LocalTimer`]).
//!
//! Register offsets and bits are those of the vendor kernel's
//! `mach-exynos/include/mach/regs-mct.h` and `mach-exynos/mct.c`.

use crate::{mmio, soc};

const G_CNT_L: usize = 0x100;
const G_CNT_U: usize = 0x104;
const G_CNT_WSTAT: usize = 0x110;
const G_COMP0_L: usize = 0x200;
const G_COMP0_U: usize = 0x204;
const G_COMP0_ADD_INCR: usize = 0x208;
const G_TCON: usize = 0x240;
const G_INT_CSTAT: usize = 0x244;
const G_INT_ENB: usize = 0x248;
const G_WSTAT: usize = 0x24C;

/// `MCT_G_TCON_START`.
const TCON_START: u32 = 1 << 8;
/// `MCT_G_TCON_COMP0_AUTO_INC`.
const TCON_COMP0_AUTO_INC: u32 = 1 << 1;
/// `MCT_G_TCON_COMP0_ENABLE`.
const TCON_COMP0_ENABLE: u32 = 1 << 0;
/// G_WSTAT bits: comparator 0 low, high, increment; TCON.
const WSTAT_COMP0_L: u32 = 1 << 0;
const WSTAT_COMP0_U: u32 = 1 << 1;
const WSTAT_COMP0_ADD_INCR: u32 = 1 << 2;
const WSTAT_TCON: u32 = 1 << 16;
/// Bit 0 of G_INT_ENB and G_INT_CSTAT is comparator 0.
const INT_COMP0: u32 = 1;

/// `EXYNOS5_CLKGATE_IP_PERIS` (`regs-clock.h:479`), and its bit 18, the gate the vendor
/// kernel's `clock-exynos5410.c` names `"st"`: the system timer, the MCT.
const CLKGATE_IP_PERIS: usize = soc::CMU_BASE + 0x1_0960;
const CLKGATE_MCT: u32 = 1 << 18;

// Generous: an uncached register read takes far longer than the time the hardware needs,
// and the bound exists only to turn a dead clock into a panic instead of a hang.
const WSTAT_POLL_LIMIT: u32 = 1_000_000;

/// Handle to the MCT global timer. Holds no state.
#[derive(Clone, Copy, Debug, Default)]
pub struct Mct;

impl Mct {
    /// Creates a handle.
    pub const fn new() -> Self {
        Self
    }

    fn reg(offset: usize) -> usize {
        soc::MCT_BASE + offset
    }

    // Writes to these registers cross into the timer's clock domain. Each sets a status bit
    // when it has been applied, cleared by writing 1 to it.
    fn wait_write(&self, mask: u32) {
        for _ in 0..WSTAT_POLL_LIMIT {
            if mmio::read(Self::reg(G_WSTAT)) & mask != 0 {
                mmio::write(Self::reg(G_WSTAT), mask);
                return;
            }
        }
        panic!("MCT write not applied, status mask {:#x}: is its clock running?", mask);
    }

    fn set_tcon(&self, value: u32) {
        mmio::write(Self::reg(G_TCON), value);
        self.wait_write(WSTAT_TCON);
    }

    /// Ungates the MCT's clock if needed, then starts the global counter if it is not running.
    /// The count is kept.
    pub fn start(&self) {
        if mmio::read(CLKGATE_IP_PERIS) & CLKGATE_MCT == 0 {
            mmio::modify(CLKGATE_IP_PERIS, 0, CLKGATE_MCT);
        }
        let tcon = mmio::read(Self::reg(G_TCON));
        if tcon & TCON_START == 0 {
            self.set_tcon(tcon | TCON_START);
        }
    }

    /// Whether the global counter runs.
    pub fn is_running(&self) -> bool {
        mmio::read(Self::reg(G_TCON)) & TCON_START != 0
    }

    /// Reads the 64-bit global counter, which counts at [`soc::MCT_CLOCK_HZ`].
    pub fn count(&self) -> u64 {
        let mut upper = mmio::read(Self::reg(G_CNT_U));
        loop {
            let lower = mmio::read(Self::reg(G_CNT_L));
            let upper_again = mmio::read(Self::reg(G_CNT_U));
            if upper == upper_again {
                return (u64::from(upper) << 32) | u64::from(lower);
            }
            upper = upper_again;
        }
    }

    /// Reads only the low 32 bits of the global counter. Wraps every 2^32 counts (~179 s).
    pub fn count_low(&self) -> u32 {
        mmio::read(Self::reg(G_CNT_L))
    }

    /// Microseconds since the counter started.
    pub fn micros(&self) -> u64 {
        self.count() / (soc::MCT_CLOCK_HZ as u64 / 1_000_000)
    }

    /// Waits `us` microseconds, polled. The counter must run: [`start`](Self::start).
    pub fn delay_us(&self, us: u64) {
        let end = self.count() + us * (soc::MCT_CLOCK_HZ as u64 / 1_000_000);
        while self.count() < end {
            core::hint::spin_loop();
        }
    }

    /// Waits `ms` milliseconds, polled.
    pub fn delay_ms(&self, ms: u64) {
        self.delay_us(ms * 1000);
    }

    /// Starts the counter and raises comparator 0's interrupt every `period` counts. On the
    /// Exynos 5410 it reaches the GIC through the interrupt combiner, group 23, source 3
    /// (`irqs.h:435` `EXYNOS5_IRQ_MCT_G0`). The handler must call
    /// [`clear_interrupt`](Self::clear_interrupt).
    pub fn start_periodic(&self, period: u32) {
        self.stop_periodic();
        self.start();

        mmio::write(Self::reg(G_COMP0_ADD_INCR), period);
        self.wait_write(WSTAT_COMP0_ADD_INCR);

        let first = self.count().wrapping_add(u64::from(period));
        mmio::write(Self::reg(G_COMP0_L), first as u32);
        self.wait_write(WSTAT_COMP0_L);
        mmio::write(Self::reg(G_COMP0_U), (first >> 32) as u32);
        self.wait_write(WSTAT_COMP0_U);

        self.clear_interrupt();
        mmio::write(Self::reg(G_INT_ENB), INT_COMP0);
        self.set_tcon(mmio::read(Self::reg(G_TCON)) | TCON_COMP0_ENABLE | TCON_COMP0_AUTO_INC);
    }

    /// Stops the comparator interrupt. The counter keeps running.
    pub fn stop_periodic(&self) {
        self.set_tcon(mmio::read(Self::reg(G_TCON)) & !(TCON_COMP0_ENABLE | TCON_COMP0_AUTO_INC));
        mmio::write(Self::reg(G_INT_ENB), 0);
    }

    /// Raises comparator 0's interrupt once, when the counter reaches `at`, replacing any
    /// earlier alarm or periodic interrupt. The comparator matches one count only: an `at`
    /// already passed raises nothing until the counter wraps, so check the counter afterwards.
    ///
    /// The interrupt handler must call [`clear_interrupt`](Self::clear_interrupt).
    pub fn set_alarm(&self, at: u64) {
        // `mct.c` `exynos4_mct_comp0_start`: the comparator off while its value changes.
        self.set_tcon(mmio::read(Self::reg(G_TCON)) & !(TCON_COMP0_ENABLE | TCON_COMP0_AUTO_INC));
        mmio::write(Self::reg(G_COMP0_L), at as u32);
        self.wait_write(WSTAT_COMP0_L);
        mmio::write(Self::reg(G_COMP0_U), (at >> 32) as u32);
        self.wait_write(WSTAT_COMP0_U);
        self.clear_interrupt();
        mmio::write(Self::reg(G_INT_ENB), INT_COMP0);
        self.set_tcon(mmio::read(Self::reg(G_TCON)) | TCON_COMP0_ENABLE);
    }

    /// Whether comparator 0 has matched and its interrupt is not cleared yet.
    pub fn interrupt_pending(&self) -> bool {
        mmio::read(Self::reg(G_INT_CSTAT)) & INT_COMP0 != 0
    }

    /// Clears a pending comparator interrupt.
    pub fn clear_interrupt(&self) {
        mmio::write(Self::reg(G_INT_CSTAT), INT_COMP0);
    }

    /// The raw write status of the global counter registers, for diagnostics.
    pub fn counter_write_status(&self) -> u32 {
        mmio::read(Self::reg(G_CNT_WSTAT))
    }
}

const L_TCNTB: usize = 0x00;
const L_ICNTB: usize = 0x08;
const L_TCON: usize = 0x20;
const L_INT_CSTAT: usize = 0x30;
const L_INT_ENB: usize = 0x34;
const L_WSTAT: usize = 0x40;

/// `MCT_L_TCON_INTERVAL_MODE`, `MCT_L_TCON_INT_START`, `MCT_L_TCON_TIMER_START`.
const L_TCON_INTERVAL_MODE: u32 = 1 << 2;
const L_TCON_INT_START: u32 = 1 << 1;
const L_TCON_TIMER_START: u32 = 1 << 0;
/// `MCT_L_UPDATE_ICNTB`.
const L_ICNTB_UPDATE: u32 = 1 << 31;
/// L_WSTAT bits: TCON, ICNTB, TCNTB.
const L_WSTAT_TCON: u32 = 1 << 3;
const L_WSTAT_ICNTB: u32 = 1 << 1;
const L_WSTAT_TCNTB: u32 = 1 << 0;
/// Bit 0 of L_INT_ENB and L_INT_CSTAT is the tick.
const L_INT_TICK: u32 = 1;
/// `TICK_BASE_CNT` in `mct.c`: each interval count takes this plus one clocks.
const L_TICK_BASE_COUNT: u32 = 1;
const L_COUNTS_PER_INTERVAL: u32 = L_TICK_BASE_COUNT + 1;
/// `mct.c` programs no fewer than 0xf interval counts.
const L_MIN_PERIOD: u32 = (0xF + 1) * L_COUNTS_PER_INTERVAL;

/// One core's interval timer: `regs-mct.h` `EXYNOS4_MCT_L_BASE(x)`, `0x300 + 0x100 * x`. It
/// raises its own SPI, [`soc::MCT_LOCAL0_IRQ`] + `cpu`, which the GIC can route to any core.
#[derive(Clone, Copy, Debug)]
pub struct LocalTimer {
    cpu: usize,
}

impl LocalTimer {
    /// The timer of the core `cpu` of the boot cluster.
    ///
    /// # Panics
    ///
    /// If there is no such core.
    pub const fn new(cpu: usize) -> Self {
        assert!(cpu < soc::CPU_COUNT);
        Self { cpu }
    }

    /// The timer of the calling core.
    pub fn this_cpu() -> Self {
        Self::new(crate::cpu::id())
    }

    /// Its GIC interrupt ID.
    pub const fn irq(&self) -> u16 {
        soc::MCT_LOCAL0_IRQ + self.cpu as u16
    }

    fn reg(&self, offset: usize) -> usize {
        soc::MCT_BASE + 0x300 + 0x100 * self.cpu + offset
    }

    fn wait_write(&self, mask: u32) {
        for _ in 0..WSTAT_POLL_LIMIT {
            if mmio::read(self.reg(L_WSTAT)) & mask != 0 {
                mmio::write(self.reg(L_WSTAT), mask);
                return;
            }
        }
        panic!("MCT local timer {} write not applied, status mask {:#x}", self.cpu, mask);
    }

    /// Raises the interrupt every `period` counts of [`soc::MCT_CLOCK_HZ`], restarting the
    /// timer if it was running.
    ///
    /// # Panics
    ///
    /// If `period` is odd (the timer divides its clock by 2 first) or below 32.
    pub fn start_periodic(&self, period: u32) {
        assert!(period >= L_MIN_PERIOD && period.is_multiple_of(L_COUNTS_PER_INTERVAL));
        self.stop();
        mmio::write(self.reg(L_TCNTB), L_TICK_BASE_COUNT);
        self.wait_write(L_WSTAT_TCNTB);
        mmio::write(self.reg(L_ICNTB), L_ICNTB_UPDATE | (period / L_COUNTS_PER_INTERVAL - 1));
        self.wait_write(L_WSTAT_ICNTB);
        mmio::write(self.reg(L_INT_ENB), L_INT_TICK);
        mmio::modify(self.reg(L_TCON), 0, L_TCON_INT_START | L_TCON_TIMER_START | L_TCON_INTERVAL_MODE);
        self.wait_write(L_WSTAT_TCON);
    }

    /// Stops the timer. An interrupt already raised stays pending until cleared.
    pub fn stop(&self) {
        let tcon = mmio::read(self.reg(L_TCON));
        if tcon & (L_TCON_INT_START | L_TCON_TIMER_START) != 0 {
            mmio::write(self.reg(L_TCON), tcon & !(L_TCON_INT_START | L_TCON_TIMER_START));
            self.wait_write(L_WSTAT_TCON);
        }
    }

    /// Clears a pending interrupt.
    pub fn clear_interrupt(&self) {
        if mmio::read(self.reg(L_INT_CSTAT)) & L_INT_TICK != 0 {
            mmio::write(self.reg(L_INT_CSTAT), L_INT_TICK);
        }
    }
}
