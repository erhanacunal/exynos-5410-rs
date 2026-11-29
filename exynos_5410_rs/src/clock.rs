//! Clock rates read back from the CMU, as the bootloader set it up.
//!
//! Only the clocks this crate needs, with the vendor kernel's tree
//! (`mach-exynos/clock-exynos5410.c`) and offsets (`mach-exynos/include/mach/regs-clock.h`,
//! from [`soc::CMU_BASE`]).

use crate::{mmio, soc};

const MPLL_CON0: usize = soc::CMU_BASE + 0x0_4100;
const EPLL_CON0: usize = soc::CMU_BASE + 0x1_0130;
const EPLL_CON1: usize = soc::CMU_BASE + 0x1_0134;
const EPLL_LOCK: usize = soc::CMU_BASE + 0x1_0030;
const PLL_ENABLE: u32 = 1 << 31;
const PLL_LOCKED: u32 = 1 << 29;
/// `mout_epll`'s mux: EPLL instead of the crystal.
const CLKSRC_TOP2_EPLL: u32 = 1 << 12;
const CLKSRC_TOP2: usize = soc::CMU_BASE + 0x1_0218;
const CLKDIV_TOP0: usize = soc::CMU_BASE + 0x1_0510;
const CLKDIV_TOP1: usize = soc::CMU_BASE + 0x1_0514;

/// Output of a PLL35xx-type PLL from its `CON0` value: `FIN * M / (P * 2^S)`
/// (`plat-samsung/include/plat/pll.h`, `s5p_get_pll35xx`).
pub fn pll35xx_hz(con0: u32) -> u32 {
    let m = u64::from((con0 >> 16) & 0x3FF);
    let p = u64::from((con0 >> 8) & 0x3F);
    let s = (con0 & 0x7) as u64;
    if p == 0 {
        return 0;
    }
    (u64::from(soc::FIN_HZ) * m / (p << s)) as u32
}

/// Output of a PLL36xx-type PLL (EPLL, VPLL) from its `CON0` and `CON1`:
/// `FIN * (M + K / 65536) / (P * 2^S)` (`s5p_get_pll36xx`), K signed in `CON1[15:0]`.
pub fn pll36xx_hz(con0: u32, con1: u32) -> u32 {
    let m = i64::from((con0 >> 16) & 0x1FF);
    let p = i64::from((con0 >> 8) & 0x3F);
    let s = (con0 & 0x7) as i64;
    let k = i64::from(con1 as u16 as i16);
    if p == 0 {
        return 0;
    }
    ((i64::from(soc::FIN_HZ) * ((m << 16) + k) / (p << s)) >> 16) as u32
}

/// Output of EPLL, a PLL2650 (`s5p_get_pll2650`: the PLL36xx formula with a 10-bit M).
pub fn pll2650_hz(con0: u32, con1: u32) -> u32 {
    let m = i64::from((con0 >> 16) & 0x3FF);
    let p = i64::from((con0 >> 8) & 0x3F);
    let s = (con0 & 0x7) as i64;
    let k = i64::from(con1 as u16 as i16);
    if p == 0 {
        return 0;
    }
    ((i64::from(soc::FIN_HZ) * ((m << 16) + k) / (p << s)) >> 16) as u32
}

/// EPLL at 400 MHz, the rate the kernel gives `sclk_mmc1` (`exynos5_epll_div`: P 3, M 200,
/// S 2, K 0), started as `exynos5_epll_set_rate` does (lock time 3000 × P, `CON1` then
/// `CON0` with the enable bit, wait for the lock), then selected by `mout_epll`'s mux. Nothing
/// else in this crate uses EPLL. Returns false if it did not lock in 10 ms.
pub fn start_epll_400mhz() -> bool {
    const P: u32 = 3;
    const M: u32 = 200;
    const S: u32 = 2;
    mmio::write(EPLL_LOCK, 3000 * P);
    mmio::modify(EPLL_CON1, 0xFFFF, 0);
    let con0 = mmio::read(EPLL_CON0) & !((0x3FF << 16) | (0x3F << 8) | 0x7);
    mmio::write(EPLL_CON0, con0 | PLL_ENABLE | (M << 16) | (P << 8) | S);
    let mct = crate::drivers::mct::Mct::new();
    let begin = mct.micros();
    while mmio::read(EPLL_CON0) & PLL_LOCKED == 0 {
        if mct.micros() - begin > 10_000 {
            return false;
        }
    }
    mmio::modify(CLKSRC_TOP2, 0, CLKSRC_TOP2_EPLL);
    true
}

/// `EPLL_CON0` and `EPLL_CON1` as read.
pub fn epll_con() -> (u32, u32) {
    (mmio::read(EPLL_CON0), mmio::read(EPLL_CON1))
}

/// `mout_epll`: EPLL if it is enabled (`CON0[31]`) and locked (`[29]`) and the mux
/// (`CLKSRC_TOP2[12]`) selects it, else 0, as nothing else is known to drive it.
pub fn epll_hz() -> u32 {
    let (con0, con1) = epll_con();
    let selected = mmio::read(CLKSRC_TOP2) & CLKSRC_TOP2_EPLL != 0;
    if con0 & PLL_ENABLE == 0 || con0 & PLL_LOCKED == 0 || !selected {
        return 0;
    }
    pll2650_hz(con0, con1)
}

/// `MPLL_CON0` as read.
pub fn mpll_con0() -> u32 {
    mmio::read(MPLL_CON0)
}

/// `mout_mpll_user`: MPLL, or the 24 MHz input if the mux (`CLKSRC_TOP2[20]`) selects it.
pub fn mpll_user_hz() -> u32 {
    if mmio::read(CLKSRC_TOP2) & (1 << 20) != 0 { pll35xx_hz(mpll_con0()) } else { soc::FIN_HZ }
}

/// `aclk_66`, the clock of the peripheral bus and of HS-I2C: `mout_mpll_user` divided by
/// `CLKDIV_TOP1[26:24] + 1` (`aclk_66_pre`) and `CLKDIV_TOP0[2:0] + 1`.
pub fn aclk_66_hz() -> u32 {
    let pre = (mmio::read(CLKDIV_TOP1) >> 24) & 0x7;
    let div = mmio::read(CLKDIV_TOP0) & 0x7;
    mpll_user_hz() / (pre + 1) / (div + 1)
}
