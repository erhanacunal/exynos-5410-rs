//! The PWM timers (the Samsung "S3C" timer block): five 32-bit down-counters, timers 0-3 with
//! an output pin (`TOUTn`). Only those four are driven here; timer 4 has no output, no compare
//! register and a different `TCON` layout.
//!
//! From the vendor kernel: `plat-samsung/pwm.c` (`pwm_config`, `pwm_enable`, `pwm_disable`) and
//! `plat-samsung/include/plat/regs-timer.h`. The block's input is `aclk_66`, through an 8-bit
//! prescaler (one for timers 0-1, one for 2-4; `TCFG0`) and a divider per timer (`TCFG1`, 1, 2,
//! 4, 8 or 16). The kernel sets both prescalers to 1 (divide by 2) at probe and picks the
//! divider in `pwm_config` (`pwm_calc_tin`): for the vibration motor's 26 kHz, 2.
//!
//! A timer counts `TCNTB` down to 0 and reloads; its output goes high when the count reaches
//! `TCMPB` (inverter off) and low at the reload. On Exynos the counter spends one hidden tick
//! at the end of each period, so the kernel writes both registers one less than it means.

use crate::{clock, mmio, soc};

const TCFG0: usize = soc::PWM_BASE;
const TCFG1: usize = soc::PWM_BASE + 0x04;
const TCON: usize = soc::PWM_BASE + 0x08;

/// `CLKGATE_IP_PERIC` (CMU + 0x10950) and the PWM block's bit, 24.
const CLKGATE_IP_PERIC: usize = soc::CMU_BASE + 0x1_0950;
const GATE_PWM: u32 = 1 << 24;

/// Why a configuration was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The duty is longer than the period.
    DutyAbovePeriod,
    /// The period is under two ticks of the timer's input, or above the 32-bit counter.
    PeriodOutOfRange,
}

/// The block's registers of one timer, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registers {
    /// `TCFG0`: prescalers (bits 0-7 timers 0-1, 8-15 timers 2-4) and dead zone.
    pub tcfg0: u32,
    /// `TCFG1`: the dividers, four bits per timer.
    pub tcfg1: u32,
    /// `TCON`: start, manual update, inverter and auto-reload bits of every timer.
    pub tcon: u32,
    /// This timer's count buffer.
    pub tcntb: u32,
    /// This timer's compare buffer.
    pub tcmpb: u32,
    /// This timer's current count.
    pub tcnto: u32,
    /// Whether the block's clock gate is open.
    pub clock_on: bool,
}

/// One of the timers with an output, 0 to 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pwm {
    timer: u8,
}

/// Opens the PWM block's clock gate.
pub fn enable_clock() {
    mmio::modify(CLKGATE_IP_PERIC, 0, GATE_PWM);
}

impl Pwm {
    /// Timer `timer`.
    ///
    /// # Panics
    ///
    /// If `timer` is above 3.
    pub const fn new(timer: u8) -> Self {
        assert!(timer < 4);
        Self { timer }
    }

    fn tcntb(&self) -> usize {
        soc::PWM_BASE + 0x0C + 0x0C * self.timer as usize
    }

    fn tcmpb(&self) -> usize {
        self.tcntb() + 0x04
    }

    fn tcnto(&self) -> usize {
        self.tcntb() + 0x08
    }

    /// Bit offset of this timer's four bits in `TCON`: timer 0 at 0 (bit 4 its dead zone), then
    /// 8, 12, 16.
    fn tcon_shift(&self) -> u32 {
        if self.timer == 0 {
            0
        } else {
            4 + 4 * u32::from(self.timer)
        }
    }

    fn tcon_start(&self) -> u32 {
        1 << self.tcon_shift()
    }

    fn tcon_manual_update(&self) -> u32 {
        2 << self.tcon_shift()
    }

    fn tcon_inverter(&self) -> u32 {
        4 << self.tcon_shift()
    }

    fn tcon_autoreload(&self) -> u32 {
        8 << self.tcon_shift()
    }

    fn prescaler_shift(&self) -> u32 {
        if self.timer < 2 { 0 } else { 8 }
    }

    /// Sets this timer's prescaler (timers 0 and 1 share one, timers 2 to 4 the other) to divide by
    /// `prescaler + 1`, and its own divider to divide by `1 << divider_log2` (0 to 4).
    ///
    /// # Panics
    ///
    /// If `divider_log2` is above 4.
    pub fn set_clock(&self, prescaler: u8, divider_log2: u8) {
        assert!(divider_log2 <= 4);
        let shift = self.prescaler_shift();
        mmio::modify(TCFG0, 0xFF << shift, u32::from(prescaler) << shift);
        let shift = 4 * u32::from(self.timer);
        mmio::modify(TCFG1, 0xF << shift, u32::from(divider_log2) << shift);
    }

    /// The rate the counter runs at: `aclk_66` through the prescaler and the divider, Hz.
    pub fn input_hz(&self) -> u32 {
        let prescaler = (mmio::read(TCFG0) >> self.prescaler_shift()) & 0xFF;
        let divider = (mmio::read(TCFG1) >> (4 * u32::from(self.timer))) & 0xF;
        // Values 5 and up select the external TCLK input on old SoCs; read them as 1/16.
        (clock::aclk_66_hz() / (prescaler + 1)) >> divider.min(4)
    }

    /// Programs `period_ns` and `duty_ns` (how long the output is high in each period) as
    /// `pwm_config` does, rounding to the nearest tick. Takes effect at the next reload, or at
    /// [`start`](Self::start). Returns the period and duty in ticks.
    pub fn config(&self, period_ns: u32, duty_ns: u32) -> Result<(u32, u32), Error> {
        if duty_ns > period_ns {
            return Err(Error::DutyAbovePeriod);
        }
        let rate = u64::from(self.input_hz());
        let ticks = |ns: u32| ((u64::from(ns) * rate + 500_000_000) / 1_000_000_000) as i64;
        let count = ticks(period_ns);
        let high = ticks(duty_ns);
        if count <= 1 || count > i64::from(u32::MAX) {
            return Err(Error::PeriodOutOfRange);
        }
        // The output is high from the compare value down to 0: compare = count - high.
        let mut compare = count - high;
        // The hardware compares only after a decrement: compare = count would never toggle.
        if compare == count {
            compare -= 1;
        }
        // The hidden tick; a compare of -1 (0xFFFFFFFF) gives a constant high.
        mmio::write(self.tcmpb(), (compare - 1) as u32);
        mmio::write(self.tcntb(), (count - 1) as u32);
        Ok((count as u32, high as u32))
    }

    /// Loads the buffers into the counter and starts it with auto-reload, the inverter off
    /// (`pwm_enable`).
    pub fn start(&self) {
        let mut tcon = mmio::read(TCON) & !self.tcon_inverter();
        tcon |= self.tcon_manual_update();
        mmio::write(TCON, tcon);
        tcon &= !self.tcon_manual_update();
        tcon |= self.tcon_autoreload() | self.tcon_start();
        mmio::write(TCON, tcon);
    }

    /// Stops it at the end of the current period: clears auto-reload, as `pwm_disable` does on
    /// Exynos (the start bit stays set).
    pub fn stop(&self) {
        mmio::modify(TCON, self.tcon_autoreload(), 0);
    }

    /// Its registers, as read.
    pub fn registers(&self) -> Registers {
        Registers {
            tcfg0: mmio::read(TCFG0),
            tcfg1: mmio::read(TCFG1),
            tcon: mmio::read(TCON),
            tcntb: mmio::read(self.tcntb()),
            tcmpb: mmio::read(self.tcmpb()),
            tcnto: mmio::read(self.tcnto()),
            clock_on: mmio::read(CLKGATE_IP_PERIC) & GATE_PWM != 0,
        }
    }
}
