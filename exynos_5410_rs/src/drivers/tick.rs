//! The SoC's own RTC (`EXYNOS5_PA_RTC`), its tick only: a one-shot timer on the 32 768 Hz clock
//! the PMIC gives it, which runs on in the chip's low-power states and wakes it from them
//! (`EXYNOS_WAKEUP_MASK` bit 2, no EINT). The time of day is the PMIC's
//! ([`rtc`](crate::drivers::rtc)).

use crate::mmio;

const BASE: usize = 0x101E_0000;
const INTP: usize = BASE + 0x30;
const CON: usize = BASE + 0x40;
const TICCNT: usize = BASE + 0x44;
/// `RTCCON`: `CTLEN` (registers writable), `TICKSEL` (bits 7:4, 0: 32 768 Hz), `TICEN`.
const CTLEN: u32 = 1 << 0;
const TICKSEL: u32 = 0xF << 4;
const TICEN: u32 = 1 << 8;
/// `INTP`: the tick and the alarm pending, cleared by writing ones.
const PENDING: u32 = 0b11;
const PENDING_TICK: u32 = 1 << 0;
const HZ: u32 = 32_768;

/// `EXYNOS5_IRQ_RTC_TIC`: SPI 44.
pub const IRQ: u16 = 32 + 44;

/// Starts the tick: pending after `seconds`, and every `seconds` from then on.
///
/// # Panics
///
/// If `seconds` is 0 or its count does not fit 32 bits (36 hours).
pub fn start(seconds: u32) {
    let count = seconds.checked_mul(HZ).filter(|&count| count > 0).expect("1 s to 36 hours");
    stop();
    let con = mmio::read(CON);
    mmio::write(CON, con | CTLEN);
    mmio::write(TICCNT, count);
    mmio::write(CON, con | CTLEN | TICEN);
    mmio::write(CON, (con | TICEN) & !CTLEN);
}

/// Stops the tick and clears what is pending.
pub fn stop() {
    let con = mmio::read(CON) & !(TICKSEL | TICEN);
    mmio::write(CON, con | CTLEN);
    mmio::write(INTP, PENDING);
    mmio::write(CON, con & !CTLEN);
}

/// Whether the time is up.
pub fn is_pending() -> bool {
    mmio::read(INTP) & PENDING_TICK != 0
}
