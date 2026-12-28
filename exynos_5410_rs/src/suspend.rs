//! Suspend to RAM: the chip's sleep mode, as the vendor kernel enters it (`mach-exynos/pm.c`,
//! `pmu.c`; `plat-samsung/pm.c` `s3c_pm_enter`).
//!
//! **Experimental: the phone goes to sleep and does not wake** (2026-12-05, `suspend_test`,
//! README). The power key, the PMIC's alarm and the SoC RTC's tick all fail; with `INFORM1`
//! left clear ([`Wake::restart`]) S-Boot's banner never shows either. The way to the secure
//! monitor's `wfi` and back works (2026-12-28, a wake-up source already pending); the wake-up
//! is lost after it, even with only the cores powered down ([`Wake::overrides`]). The kernel's
//! idle way down ([`Wake::idle`]) does wake, from its AFTR and LPA states. What was
//! measured is in the README. Everything but the alive block, the PMU and
//! DRAM (in self-refresh) loses its power; the secure firmware brings DRAM back on a wake-up
//! and sends the core to [`resume`](self) at `INFORM0` of the Non-secure SYSRAM page.
//!
//! [`enter`] on core 0 of the A15 cluster, the other cores off (or held by the firmware):
//!
//! 1. saves what loses its power and the program needs back: the GIC (distributor and this
//!    core's interface), the combiner's enables, the GPIO banks outside the alive block
//!    (`samsung_pm_save_gpios`), the console's UART (`s3c_pm_save_uarts`), the clock
//!    controller's registers the kernel saves (`exynos5410_clock_save`), the MCT's count;
//! 2. sets each GPIO's power-down state to "keep the previous state" (`CONPDN` = 3) with its
//!    pull, so the pins hold still through the sleep (the kernel uses the board's sleep table;
//!    this keeps whatever the program set);
//! 3. programs the PMU as `exynos_pmu_init` (the stable counters, no L2 retention, delayed reset
//!    assertion), `exynos_pm_suspend` and `exynos_pm_prepare` do: the central sequencer to
//!    wait for this core's `wfi`, the `SYS_SLEEP` column of `exynos5410_pmu_config`, the
//!    clock sources unmasked, the wake-up masks ([`Wake`]), `INFORM1` = 0xBAD and `INFORM0` =
//!    the resume entry in the Non-secure SYSRAM page;
//! 4. saves its own state (`__exynos_sleep_suspend`: the callee-saved registers, the CP15 state
//!    of the MMU), cleans every cache level, masks the low-power interfaces (`LPI_MASK`), sets
//!    the dummy transitions (`exynos_set_dummy_state`) and calls `SMC_CMD_SLEEP`.
//!
//! On a wake-up the firmware resumes DRAM and jumps to `__exynos_sleep_resume` (startup.s):
//! vectors, stacks, VFP, the caches invalidated, the MMU on, the CP15 state back, and
//! `__exynos_sleep_suspend` returns. Then, as `exynos_pm_resume` and the drivers' resumes do:
//! the sequencer back, the clock registers, the GPIOs and the UART put back while the pads are
//! still held, the pads let go (`PAD_RET_*_OPTION`), the GIC and the combiner, the MCT started.
//! What each block looked like on waking is in the [`Report`], before it was put back. Last,
//! every PMU and clock register the preparation changed is written back as it was, `INFORM0`
//! and `INFORM1` too: the kernel leaves them, but a program started after a restart (which
//! keeps them) would find the chip set for sleep.
//!
//! If the PMU did not go to sleep (a wake-up source was already pending: the kernel's "early
//! wakeup"), the firmware returns from the SMC and [`enter`] undoes the preparation.
//!
//! # What is left to the caller
//!
//! Every device outside the alive block loses its state: the display, the touch screen, the
//! eMMC's and WiFi's hosts, I2C, SPI, I2S, the GPU, the timers but the MCT. The main PLLs
//! (APLL, MPLL, BPLL, KPLL) are the bootloader's again, so the A15 and A7 clocks
//! ([`cpufreq`](crate::cpufreq), [`kfcfreq`](crate::kfcfreq)) must be set anew; CPLL, DPLL,
//! IPLL, EPLL and VPLL are reported, not restored. The MCT's count starts again where the
//! firmware leaves it: [`Report::mct_after`]. The caller turns the devices off before and on
//! after, and configures the wake-up interrupts ([`Eint::configure`](crate::drivers::eint::Eint::configure)).

use core::cell::UnsafeCell;

use crate::drivers::mct::Mct;
use crate::{console, cpu, mmio, mmu, smc, soc};

const PMU: usize = soc::PMU_BASE;
const CMU: usize = soc::CMU_BASE;

/// `EXYNOS_CENTRAL_SEQ_CONFIGURATION`, and its `CENTRAL_LOWPWR_CFG`: cleared to let the
/// sequencer go down, set again by the PMU when it wakes.
const CENTRAL_SEQ_CONFIGURATION: usize = PMU + 0x0200;
const CENTRAL_LOWPWR_CFG: u32 = 1 << 16;
/// `EXYNOS_CENTRAL_SEQ_OPTION`: the cores whose `STANDBYWFI` the sequencer waits for.
const CENTRAL_SEQ_OPTION: usize = PMU + 0x0208;
/// `EXYNOS5410_USE_STANDBY_WFI_ALL`.
const USE_STANDBY_WFI_ALL: u32 = 0xFF << 4;
/// `EXYNOS5410_ARM_USE_STANDBY_WFI0`, `EXYNOS5410_KFC_USE_STANDBY_WFI0`.
const ARM_USE_STANDBY_WFI0: u32 = 1 << 4;
const KFC_USE_STANDBY_WFI0: u32 = 1 << 8;
/// `EXYNOS_SEQ_TRANSITION(n)`, `EXYNOS_SEQ_COREBLK_TRANSITION(n)`.
const SEQ_TRANSITION: usize = PMU + 0x0220;
const SEQ_COREBLK_TRANSITION: usize = PMU + 0x0260;
/// `EXYNOS_RST_STAT`.
const RST_STAT: usize = PMU + 0x0404;
/// `EXYNOS_WAKEUP_STAT`, `EXYNOS_EINT_WAKEUP_MASK`, `EXYNOS_WAKEUP_MASK`.
const WAKEUP_STAT: usize = PMU + 0x0600;
const EINT_WAKEUP_MASK: usize = PMU + 0x0604;
const WAKEUP_MASK: usize = PMU + 0x0608;
/// `EXYNOS_INFORM2`: `exynos_cpu_suspend` writes 0xcd0a0002 there.
const INFORM2: usize = PMU + 0x0808;
const INFORM3: usize = PMU + 0x080C;
const INFORM2_SLEEP: u32 = 0xcd0a_0002;
/// `EXYNOS_IROM_DATA2`: which cluster sleeps (`exynos_set_core_flag`: `ARM` = 1, `KFC` = 0).
const IROM_DATA2: usize = PMU + 0x0988;
/// `EXYNOS_PMU_DEBUG`: bit 0 set while `CLKOUT` is off.
const PMU_DEBUG: usize = PMU + 0x0A00;
/// `EXYNOS5_XXTI_SYS_PWR_REG`: the crystal kept running through the sleep when `CLKOUT` uses
/// it (`exynos5410_enable_xxti`).
const XXTI_SYS_PWR: usize = PMU + 0x1284;
/// `EXYNOS5410_LPI_MASK0`-`2`, `EXYNOS5410_LPI_NOC_MASK0`-`2`.
const LPI_MASK: [usize; 3] = [PMU + 0x0004, PMU + 0x0008, PMU + 0x000C];
const LPI_NOC_MASK: [usize; 3] = [PMU + 0x159C, PMU + 0x15A0, PMU + 0x15A4];
/// `ATB_ISP_ARM | ATB_KFC | ATB_NOC`.
const LPI_ATB: u32 = (1 << 12) | (1 << 13) | (1 << 14);
/// `EXYNOS_ARM_CORE_OPTION(n)`, n = 0 to 7.
const fn core_option(n: usize) -> usize {
    PMU + 0x2008 + 0x80 * n
}
/// `EXYNOS5410_ARM_COMMON_OPTION`, `EXYNOS5410_KFC_COMMON_OPTION`.
const ARM_COMMON_OPTION: usize = PMU + 0x2508;
const KFC_COMMON_OPTION: usize = PMU + 0x2588;
/// `EXYNOS_L2_OPTION(n)`, and its `EXYNOS5_USE_RETENTION`.
const L2_OPTION: [usize; 2] = [PMU + 0x2608, PMU + 0x2688];
const USE_RETENTION: u32 = 1 << 4;
/// `EXYNOS5_USE_SC_FEEDBACK`, `EXYNOS5_USE_SC_COUNTER`.
const USE_SC_FEEDBACK: u32 = 1 << 1;
const USE_SC_COUNTER: u32 = 1 << 0;
/// `EXYNOS_USE_DELAYED_RESET_ASSERTION`.
const USE_DELAYED_RESET_ASSERTION: u32 = 1 << 12;
/// `EXYNOS5_SKIP_DEACTIVATE_ACEACP_IN_PWDN`.
const SKIP_DEACTIVATE_ACEACP_IN_PWDN: u32 = 1 << 7;
/// `exynos5410_list_feed`, beyond the cores' options: the common blocks, the domains, TOP.
const FEED_OPTIONS: [usize; 11] = [
    ARM_COMMON_OPTION,
    KFC_COMMON_OPTION,
    PMU + 0x4008, // GSCL
    PMU + 0x4028, // ISP
    PMU + 0x4068, // MFC
    PMU + 0x4088, // G3D
    PMU + 0x40A8, // DISP0
    PMU + 0x40C8, // DISP1
    PMU + 0x40E8, // MAU
    PMU + 0x2C48, // TOP_PWR
    PMU + 0x2CC8, // TOP_PWR_SYSMEM
];
/// `exynos_pmu_init`'s stable counters: `XXTI_DURATION3`, `EXT_REGULATOR_DURATION3`,
/// `LOGIC_RESET_DURATION3`.
const DURATIONS: [(usize, u32); 3] = [(PMU + 0x343C, 0x3A98), (PMU + 0x361C, 0x3FFF), (PMU + 0x2D1C, 0xF)];
/// The pads' retention, let go by writing `1 << 28` to each (`exynos_pm_resume`, 5410 branch).
const PAD_RETENTION: [usize; 12] = [
    PMU + 0x3008, // DRAM
    PMU + 0x3028, // MAUDIO
    PMU + 0x3048, // JTAG
    PMU + 0x30C8, // GPIO
    PMU + 0x30E8, // UART
    PMU + 0x3108, // MMCA
    PMU + 0x3128, // MMCB
    PMU + 0x3148, // MMCC
    PMU + 0x3168, // HSI
    PMU + 0x3188, // EBIA
    PMU + 0x31A8, // EBIB
    PMU + 0x31C8, // SPI
];
const PAD_RELEASE: u32 = 1 << 28;

/// `exynos5410_pmu_config`'s `SYS_SLEEP` column: (offset from the PMU, value). The values the
/// kernel's `exynos5410_rev21_pmu_config` gives older chips are the same for sleep.
const SLEEP_CONFIG: [(u16, u8); 127] = [
    (0x1000, 0), (0x1004, 0), (0x1008, 0), // ARM_CORE0, DIS_IRQ local, central
    (0x1010, 0), (0x1014, 0), (0x1018, 0), // ARM_CORE1
    (0x1020, 0), (0x1024, 0), (0x1028, 0), // ARM_CORE2
    (0x1030, 0), (0x1034, 0), (0x1038, 0), // ARM_CORE3
    (0x1040, 0), (0x1044, 0), (0x1048, 0), // KFC_CORE0
    (0x1050, 0), (0x1054, 0), (0x1058, 0), // KFC_CORE1
    (0x1060, 0), (0x1064, 0), (0x1068, 0), // KFC_CORE2
    (0x1070, 0), (0x1074, 0), (0x1078, 0), // KFC_CORE3
    (0x1090, 0), (0x1094, 0), (0x1098, 0), // ISP_ARM
    (0x10A0, 0), // ARM_COMMON
    (0x10B0, 0), // KFC_COMMON
    (0x10C0, 0), // ARM_L2
    (0x10D0, 0), // KFC_L2
    (0x1100, 0), (0x1104, 0), (0x110C, 0), // CMU ACLKSTOP, SCLKSTOP, RESET
    (0x1120, 0), (0x1124, 0), (0x112C, 0), // the same, SYSMEM
    (0x1130, 1), // DRAM_FREQ_DOWN
    (0x1134, 1), // DDRPHY_DLLOFF
    (0x1138, 1), // DDRPHY_DLLLOCK
    (0x1140, 0), (0x1144, 0), (0x1148, 0), (0x114C, 0), // APLL, MPLL, VPLL, EPLL
    (0x1150, 0), (0x1154, 0), (0x1158, 0), (0x115C, 0), // BPLL, CPLL, DPLL, IPLL
    (0x1160, 0), (0x1164, 0), (0x1170, 0), // KPLL, MPLLUSER, BPLLUSER
    (0x1180, 0), (0x1184, 1), (0x1188, 0), // TOP_BUS, TOP_RETENTION, TOP_PWR
    (0x1190, 0), (0x1194, 1), (0x1198, 0), // the same, SYSMEM
    (0x11A0, 0), (0x11A4, 1), // LOGIC_RESET, OSCCLK_GATE
    (0x11B0, 0), (0x11B4, 1), // the same, SYSMEM
    (0x11C0, 3), (0x11C8, 3), (0x11CC, 3), (0x11D0, 3), // ONENANDXL, G2D, USBDEV, USBDEV1 memories
    (0x11D4, 3), (0x11D8, 3), (0x11DC, 3), (0x11E0, 3), // SDMMC, CSSYS, SECSS, ROTATOR
    (0x11E4, 3), (0x11E8, 3), (0x11EC, 3), (0x11F0, 3), // INTRAM, INTROM, JPEG, SFMC0
    (0x11F4, 3), (0x11F8, 3), (0x11FC, 3), // SFMC1, HSI, MCUIOP
    (0x1200, 0), (0x1204, 0), // PAD_RETENTION DRAM, MAU
    (0x1210, 0), (0x1214, 0), (0x1218, 0), (0x121C, 0), // GPIO, UART, MMC0, MMC1
    (0x1220, 0), (0x1224, 0), (0x1228, 0), (0x122C, 0), // MMC2, HSI, EBIA, EBIB
    (0x1230, 0), (0x1234, 0), // SPI, GPIO_COREBLK
    (0x1240, 0), (0x1250, 0), (0x1260, 0), // PAD_ISOLATION, ISOLATION_SYSMEM, ALV_SEL
    (0x1280, 0), (0x1284, 0), (0x12C0, 0), // XUSBXTI, XXTI, EXT_REGULATOR
    (0x1300, 0), (0x1320, 0), (0x1340, 0), // GPIO_MODE, SYSMEM, MAU
    (0x1344, 0), (0x1348, 0), // TOP_ASB_RESET, TOP_ASB_ISOLATION
    (0x1400, 0), (0x1404, 0), (0x1408, 0), (0x140C, 0), // GSCL, ISP, MFC, G3D
    (0x1410, 0), (0x1414, 0), (0x1418, 0), // DISP0, DISP1, MAU
    (0x1480, 0), (0x1484, 0), (0x1488, 0), (0x148C, 0), // CMU_CLKSTOP of the same
    (0x1490, 0), (0x1494, 0), (0x1498, 0),
    (0x14C0, 0), (0x14C4, 0), (0x14C8, 0), (0x14CC, 0), // CMU_SYSCLK
    (0x14D0, 0), (0x14D4, 0), (0x14D8, 0),
    (0x1580, 0), (0x1584, 0), (0x1588, 0), (0x158C, 0), // CMU_RESET
    (0x1590, 0), (0x1594, 0), (0x1598, 0),
];

/// `exynos5_set_clksrc` and `exynos5410_set_clksrc`: unmasked before the sequencer runs.
const CLKSRC_UNMASK: [usize; 13] = [
    CMU + 0x10310, // CLKSRC_MASK_TOP
    CMU + 0x10320, // GSCL
    CMU + 0x1032C, // DISP1_0
    CMU + 0x10334, // MAUDIO
    CMU + 0x10340, // FSYS
    CMU + 0x10350, // PERIC0
    CMU + 0x10354, // PERIC1
    CMU + 0x10370, // ISP
    CMU + 0x04300, // CPERI
    CMU + 0x10324, // DISP0_0
    CMU + 0x10328, // DISP0_1
    CMU + 0x10330, // DISP1_1
    CMU + 0x10728, // CLKGATE_BUS_DISP1
];
/// `EXYNOS5_CLKGATE_IP_GSCL0` and `EXYNOS5410_CLKGATE_GSCALER0_3` (`exynos_clkgate_ctrl`).
const CLKGATE_IP_GSCL0: usize = CMU + 0x10910;
const CLKGATE_GSCALER0_3: u32 = 0xF << 14;

/// `exynos5410_clock_save`, the clock controller's registers the kernel puts back on resume
/// (offsets from the CMU). Only those of the TOP block (0x1xxxx) are put back here: the others
/// (CPU, CPERI, ACP, CDREX: DRAM's, KFC) the bootloader sets as it wakes the chip, and are only
/// compared.
const CLOCKS: [u32; 64] = [
    0x00200, 0x04200, 0x04204, 0x10210, 0x10214, 0x10218, 0x1021C, 0x10240, 0x20200, 0x10224, 0x10228,
    0x1022C, 0x10230, 0x28200, 0x10250, 0x10254, 0x10220, 0x1053C, 0x20500, 0x20504, 0x08500, 0x10510,
    0x10514, 0x10518, 0x1051C, 0x10548, 0x1054C, 0x10550, 0x10520, 0x10524, 0x10528, 0x1052C, 0x10530,
    0x10558, 0x1055C, 0x10560, 0x10564, 0x10568, 0x1056C, 0x04504, 0x10728, 0x10950, 0x10960, 0x10944,
    0x10910, 0x10920, 0x10934, 0x08800, 0x10924, 0x10928, 0x1092C, 0x10930, 0x20900, 0x04900, 0x00800,
    0x10244, 0x10350, 0x10340, 0x10324, 0x1032C, 0x10354, 0x10334, 0x10728, 0x10740,
];
/// `CPLL_CON0`, `DPLL_CON0`, `IPLL_CON0`, `EPLL_CON0`, `VPLL_CON0` and the main PLLs'
/// (`APLL_CON0`, `MPLL_CON0`, `BPLL_CON0`, `KPLL_CON0`): compared only.
const PLLS: [u32; 9] = [0x10120, 0x10128, 0x10150, 0x10130, 0x10140, 0x00100, 0x04100, 0x20110, 0x28100];

/// The GPIO banks outside the alive block (`exynos5410_gpios_LB`, `_RT` before GPX, `_C2C`):
/// the AUDIO block's GPZ the kernel does not save either.
const GPIO_BANKS: usize = 9 + 31 + 5;
const fn gpio_bank(n: usize) -> usize {
    if n < 9 {
        soc::GPIO_LB_BASE + 0x20 * n
    } else if n < 40 {
        soc::GPIO_RT_BASE + 0x20 * (n - 9)
    } else {
        soc::GPIO_C2C_BASE + [0x00, 0x20, 0x60, 0x80, 0xC0][n - 40]
    }
}
/// A bank's registers: CON, DAT, PUD, DRV, CONPDN, PUDPDN.
const GPIO_REGS: usize = 6;
const GPIO_CONPDN: usize = 0x10;
const GPIO_PUDPDN: usize = 0x14;
/// `CONPDN`: 2 bits a pin, 3 = keep the previous state.
const CONPDN_PREVIOUS: u32 = 0xFFFF;

/// The console UART's registers `s3c_pm_save_uarts` keeps: ULCON, UCON, UFCON, UMCON, UBRDIV,
/// UFRACVAL, UINTM.
const UART_REGS: [usize; 7] = [0x00, 0x04, 0x08, 0x0C, 0x28, 0x2C, 0x38];

/// GIC lines saved, at most.
const GIC_LINES: usize = 256;
const GICD: usize = soc::GIC_DIST_BASE;
const GICC: usize = soc::GIC_CPU_BASE;
/// The combiner's eight blocks of four groups: their `ENABLE_SET`.
const COMBINER_BLOCKS: usize = 8;

/// `SMC_CMD_SLEEP`.
const SMC_CMD_SLEEP: u32 = -3i32 as u32;
/// Where the firmware looks for the resume address and the sleep mark (`pm.c` `REG_INFORM0`,
/// `REG_INFORM1`, TrustZone case).
const NS_INFORM0: usize = soc::SYSRAM_NS_BASE + 0x8;
const NS_INFORM1: usize = soc::SYSRAM_NS_BASE + 0xC;
/// The PMU's own `INFORM0` / `INFORM1`: what the bootloader's non-secure trampoline (the code at
/// the start of the non-secure SYSRAM page, where a waking core enters the normal world) reads:
/// `INFORM1` not 0 → cleared, and a jump to `INFORM0`. Written too, besides the SYSRAM's.
const PMU_INFORM0: usize = PMU + 0x0800;
const PMU_INFORM1: usize = PMU + 0x0804;
/// The boot core's state word (`REG_CPU_STATE_ADDR`, `set_boot_flag`: C2, SWITCH, HOTPLUG), which
/// the bootloader reads for the core that wakes; Linux's 5420 code clears it before the sleep
/// (`exynos5420_pm_prepare`: "the U-Boot is setting the cpu state with low power flag").
const NS_CPU_STATE: usize = soc::SYSRAM_NS_BASE + 0x28;
/// `exynos_pmu_init`'s (5410 and 5420): serialized wake-up of the A15s, `ARM_INTR_SPREAD_ENABLE`,
/// `ARM_INTR_SPREAD_USE_STANDBYWFI`, and `UP_SCHEDULER`.
const SPREAD: [(usize, u32); 3] = [(PMU + 0x0100, 0xF), (PMU + 0x0104, 0xF), (PMU + 0x0120, 1)];
/// `REG_DIRECTGO_FLAG`, `REG_DIRECTGO_ADDR` and `EXYNOS_CHECK_DIRECTGO` (`cpuidle.c`).
const NS_DIRECTGO_FLAG: usize = soc::SYSRAM_NS_BASE + 0x20;
const NS_DIRECTGO_ADDR: usize = soc::SYSRAM_NS_BASE + 0x24;
const CHECK_DIRECTGO: u32 = 0xFCBA_0D10;
/// A core's boot mode in its state word (`plat/cpu.h`): idle, back to `NS_DIRECTGO_ADDR`.
const C2_STATE: u32 = 1 << 3;
/// `SMC_CMD_SAVE`, `SMC_CMD_SHUTDOWN` and their arguments (`mach/smc.h`).
const SMC_CMD_SAVE: u32 = -6i32 as u32;
const SMC_CMD_SHUTDOWN: u32 = -7i32 as u32;
const OP_TYPE_CORE: u32 = 0;
const OP_TYPE_CLUSTER: u32 = 1;
const SMC_POWERSTATE_IDLE: u32 = 1;
/// `EXYNOS_CHECK_SLEEP`.
const CHECK_SLEEP: u32 = 0xBAD;

/// The wake-up sources.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Wake {
    /// External interrupts EINT0-31 that wake the chip, a bit each (`EXYNOS_EINT_WAKEUP_MASK`).
    /// The caller configures them ([`Eint::configure`](crate::drivers::eint::Eint::configure), unmasked) and clears what is pending.
    pub eints: u32,
    /// The SoC's own RTC's alarm and tick (`EXYNOS_WAKEUP_MASK` bits 1 and 2). The phone does
    /// not use that clock; the PMIC's alarm comes as an EINT.
    pub soc_rtc: bool,
    /// A test of the wake-up alone: `INFORM1` left without the sleep's mark, so the bootloader
    /// takes the wake-up for a reset and boots (its banner on the console) instead of resuming.
    pub restart: bool,
    /// A test of the sleep's depth: PMU registers (offset, value) written over the
    /// `SYS_SLEEP` column, to keep some blocks powered. Empty for the real sleep.
    pub overrides: &'static [(u16, u8)],
    /// The kernel's idle way down (`cpuidle.c`, `exynos_enter_core0_aftr` and `_lpa`) instead of
    /// its suspend's: `SMC_CMD_SAVE` and `SMC_CMD_SHUTDOWN`, the core's boot mode `C2_STATE`,
    /// which sends the waking core straight to the resume address. With `overrides` giving the
    /// `SYS_AFTR` or `SYS_LPA` column.
    pub idle: bool,
}

/// The `SYS_LPA` column of `exynos5410_pmu_config` where it differs from `SYS_SLEEP`, for
/// [`Wake::overrides`] with [`Wake::idle`]: TOP and the audio block kept, the cores, the L2 and
/// most clocks down, DRAM in self-refresh. The local power domains must be off before.
#[rustfmt::skip]
pub const LPA: &[(u16, u8)] = &[
    (0x110C, 1), (0x112C, 1), (0x1130, 0), (0x1138, 0), (0x114C, 1), (0x1188, 3),
    (0x1194, 0), (0x11A0, 1), (0x11A4, 0), (0x11B0, 1), (0x11B4, 0), (0x11E4, 0),
    (0x1204, 1), (0x1240, 1), (0x1280, 1), (0x1284, 1), (0x12C0, 1), (0x1320, 1),
    (0x1340, 1), (0x1344, 1), (0x1418, 7), (0x1498, 1), (0x14D8, 1), (0x1598, 1),
];

/// At most this many differences are kept by a [`Diffs`].
pub const DIFFS_KEPT: usize = 8;

/// The registers of a block that read differently on waking than before the sleep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Diffs {
    /// How many were compared.
    pub compared: u32,
    /// How many differed.
    pub count: u32,
    /// The first of them: address, before, on waking.
    pub first: [(u32, u32, u32); DIFFS_KEPT],
}

impl Diffs {
    fn note(&mut self, address: usize, before: u32, after: u32) {
        self.compared += 1;
        if before != after {
            if (self.count as usize) < DIFFS_KEPT {
                self.first[self.count as usize] = (address as u32, before, after);
            }
            self.count += 1;
        }
    }

    /// The differences kept.
    pub fn kept(&self) -> &[(u32, u32, u32)] {
        &self.first[..(self.count as usize).min(DIFFS_KEPT)]
    }
}

/// What [`enter`] saw.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report {
    /// The chip slept and came back through the resume entry.
    pub resumed: bool,
    /// The firmware returned from `SMC_CMD_SLEEP`: what it returned.
    pub smc_answer: Option<u32>,
    /// The sequencer did not go down (`CENTRAL_LOWPWR_CFG` still clear on return): a wake-up
    /// source was pending already, the kernel's early wakeup.
    pub early_wakeup: bool,
    /// The PMU's cores' status registers before, PMU cores 0-7.
    pub cores: [u32; 8],
    /// `EXYNOS_WAKEUP_STAT` on waking: bit 0 an EINT, bit 1 the SoC's RTC alarm.
    pub wakeup_stat: u32,
    /// The EINT pending registers (GPX0-3's) on waking.
    pub eint_pending: [u32; 4],
    /// `EXYNOS_RST_STAT` before and on waking.
    pub rst_stat: (u32, u32),
    /// The MCT's count before (just before the SMC) and on waking, and whether it ran then.
    pub mct_before: u64,
    /// See `mct_before`.
    pub mct_after: u64,
    /// See `mct_before`.
    pub mct_running: bool,
    /// The clock controller's saved registers.
    pub clocks: Diffs,
    /// The PLLs.
    pub plls: Diffs,
    /// The GPIO banks.
    pub gpio: Diffs,
    /// The console UART.
    pub uart: Diffs,
    /// The GIC.
    pub gic: Diffs,
    /// The combiner.
    pub combiner: Diffs,
    /// The PMU registers [`enter`] set for the sleep, as they read on waking.
    pub pmu: Diffs,
}

/// Why [`enter`] did not sleep. Nothing was changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The MMU is off.
    MmuOff,
    /// Not on core 0 of a cluster.
    NotCore0,
    /// No wake-up source given: the kernel refuses too ("bad things seem to happen").
    NoWakeSource,
    /// The GIC has more lines than are saved.
    GicLines(usize),
}

/// What `__exynos_sleep_suspend` saves; the layout of `SLEEP_CTX_*` in startup.s.
#[repr(C, align(64))]
struct Context {
    sp: u32,
    lr: u32,
    r4_r11: [u32; 8],
    d8_d15: [u64; 8],
    fpscr: u32,
    sctlr: u32,
    ttbr0: u32,
    ttbr1: u32,
    ttbcr: u32,
    dacr: u32,
    contextidr: u32,
    tpidrurw: u32,
    tpidruro: u32,
    tpidrprw: u32,
    cpacr: u32,
}

const _: () = assert!(core::mem::offset_of!(Context, d8_d15) == 40);
const _: () = assert!(core::mem::offset_of!(Context, fpscr) == 104);
const _: () = assert!(core::mem::offset_of!(Context, cpacr) == 144);

/// Everything saved across a sleep; the context first, where `__exynos_sleep_context_addr`
/// points.
#[repr(C)]
struct Saved {
    context: Context,
    clocks: [u32; CLOCKS.len()],
    plls: [u32; PLLS.len()],
    gpio: [[u32; GPIO_REGS]; GPIO_BANKS],
    uart: [u32; UART_REGS.len()],
    gicd_ctlr: u32,
    gicc_ctlr: u32,
    gicc_pmr: u32,
    gic_enable: [u32; GIC_LINES / 32],
    gic_priority: [u32; GIC_LINES / 4],
    gic_target: [u32; GIC_LINES / 4],
    gic_config: [u32; GIC_LINES / 16],
    combiner: [u32; COMBINER_BLOCKS],
    pmu: [(u32, u32); TOUCHED],
    pmu_len: usize,
    smc_answer: u32,
}

struct State(UnsafeCell<Saved>);
// SAFETY: only `enter` touches it, on one core with IRQs masked, and the resume path, which is
// the same call coming back.
unsafe impl Sync for State {}

static STATE: State = State(UnsafeCell::new(Saved {
    context: Context {
        sp: 0,
        lr: 0,
        r4_r11: [0; 8],
        d8_d15: [0; 8],
        fpscr: 0,
        sctlr: 0,
        ttbr0: 0,
        ttbr1: 0,
        ttbcr: 0,
        dacr: 0,
        contextidr: 0,
        tpidrurw: 0,
        tpidruro: 0,
        tpidrprw: 0,
        cpacr: 0,
    },
    clocks: [0; CLOCKS.len()],
    plls: [0; PLLS.len()],
    gpio: [[0; GPIO_REGS]; GPIO_BANKS],
    uart: [0; UART_REGS.len()],
    gicd_ctlr: 0,
    gicc_ctlr: 0,
    gicc_pmr: 0,
    gic_enable: [0; GIC_LINES / 32],
    gic_priority: [0; GIC_LINES / 4],
    gic_target: [0; GIC_LINES / 4],
    gic_config: [0; GIC_LINES / 16],
    combiner: [0; COMBINER_BLOCKS],
    pmu: [(0, 0); TOUCHED],
    pmu_len: 0,
    smc_answer: 0,
}));

core::arch::global_asm!(
    ".pushsection .rodata.exynos_sleep_context_addr, \"a\", %progbits",
    ".p2align 2",
    ".global __exynos_sleep_context_addr",
    "__exynos_sleep_context_addr:",
    ".word {state}",
    ".popsection",
    state = sym STATE,
);
const _: () = assert!(core::mem::offset_of!(Saved, context) == 0);

unsafe extern "C" {
    fn __exynos_sleep_resume();
    fn __exynos_sleep_suspend(context: *mut Context, finish: extern "C" fn(*mut Context)) -> u32;
}

/// The address the firmware jumps to on waking.
pub fn resume_address() -> u32 {
    __exynos_sleep_resume as *const () as usize as u32
}

/// Puts the chip to sleep until one of `wake` comes, and back; see the module documentation.
/// Call it on core 0 of the A15 cluster with the other cores off and the devices the caller
/// uses turned off. Returns what it saw, whether the chip slept ([`Report::resumed`]) or not.
pub fn enter(mct: Mct, wake: Wake) -> Result<Report, Error> {
    if !mmu::is_enabled() {
        return Err(Error::MmuOff);
    }
    if cpu::id() != 0 {
        return Err(Error::NotCore0);
    }
    if wake.eints == 0 && !wake.soc_rtc {
        return Err(Error::NoWakeSource);
    }
    let lines = gic_lines();
    if lines > GIC_LINES {
        return Err(Error::GicLines(lines));
    }
    console::flush();
    let irq_was_masked = cpu::mask_irq();
    // SAFETY: IRQs are masked and this is the one caller (module documentation).
    let saved = unsafe { &mut *STATE.0.get() };
    let mut report = Report {
        cores: core::array::from_fn(|n| mmio::read(PMU + 0x2004 + 0x80 * n)),
        ..Report::default()
    };
    let rst_before = mmio::read(RST_STAT);
    let inform = (mmio::read(INFORM2), mmio::read(INFORM3));

    save(saved, lines);
    saved.pmu_len = 0;
    for address in touched() {
        saved.pmu[saved.pmu_len] = (address as u32, mmio::read(address));
        saved.pmu_len += 1;
    }
    let pmu_set = prepare(wake);

    let last = if wake.idle { finish_idle } else { finish };
    report.mct_before = mct.count();
    // SAFETY: the context is this module's; `finish` either never returns (the chip sleeps and
    // the call comes back through `__exynos_sleep_resume`, the callee-saved state and the MMU's
    // restored, as a call would return) or returns normally.
    let resumed = unsafe { __exynos_sleep_suspend(&raw mut saved.context, last) } == 1;

    // Awake (or never asleep). Nothing but registers and this stack is used until the clocks
    // and the UART are back.
    mmio::write(CENTRAL_SEQ_OPTION, USE_STANDBY_WFI_ALL);
    let sequence = mmio::read(CENTRAL_SEQ_CONFIGURATION);
    report.early_wakeup = sequence & CENTRAL_LOWPWR_CFG == 0;
    if report.early_wakeup {
        mmio::write(CENTRAL_SEQ_CONFIGURATION, sequence | CENTRAL_LOWPWR_CFG);
    }
    report.resumed = resumed;
    if !resumed && !wake.idle {
        lpi_mask(false);
    }
    if !resumed {
        report.smc_answer = Some(saved.smc_answer);
    }
    report.wakeup_stat = mmio::read(WAKEUP_STAT);
    report.eint_pending = core::array::from_fn(|bank| mmio::read(soc::GPIO_RT_BASE + 0xF40 + 4 * bank));
    report.rst_stat = (rst_before, mmio::read(RST_STAT));
    for &(address, value) in pmu_set.iter() {
        // The bits above a register's field (1 to 3 bits wide) read as ones.
        let now = mmio::read(address);
        let same = (1..=3).any(|width| now == value | (u32::MAX << width));
        report.pmu.note(address, value, if same { value } else { now });
    }

    restore(saved, lines, &mut report, resumed);
    set_dummy_state(false);
    // What the sleep's preparation changed, as it was: unlike Linux, the program that runs
    // after this one (a restart keeps the PMU's and the SYSRAM's registers) knows nothing of
    // it, and the bootloader must not take the next reset for a wake-up (`INFORM1`).
    for &(address, value) in &saved.pmu[..saved.pmu_len] {
        mmio::write(address as usize, value);
    }
    mmio::write(INFORM2, inform.0);
    mmio::write(INFORM3, inform.1);

    report.mct_running = mct.is_running();
    mct.start();
    report.mct_after = mct.count();
    cpu::restore_irq(irq_was_masked);
    Ok(report)
}

fn gic_lines() -> usize {
    ((mmio::read(GICD + 0x004) & 0x1F) as usize + 1) * 32
}

fn save(saved: &mut Saved, lines: usize) {
    for (value, &offset) in saved.clocks.iter_mut().zip(CLOCKS.iter()) {
        *value = mmio::read(CMU + offset as usize);
    }
    for (value, &offset) in saved.plls.iter_mut().zip(PLLS.iter()) {
        *value = mmio::read(CMU + offset as usize);
    }
    for (bank, regs) in saved.gpio.iter_mut().enumerate() {
        let base = gpio_bank(bank);
        for (index, value) in regs.iter_mut().enumerate() {
            *value = mmio::read(base + 4 * index);
        }
    }
    let uart = console::uart().id().base();
    for (value, &offset) in saved.uart.iter_mut().zip(UART_REGS.iter()) {
        *value = mmio::read(uart + offset);
    }
    saved.gicd_ctlr = mmio::read(GICD);
    saved.gicc_ctlr = mmio::read(GICC);
    saved.gicc_pmr = mmio::read(GICC + 0x04);
    for (n, value) in saved.gic_enable.iter_mut().enumerate().take(lines / 32) {
        *value = mmio::read(GICD + 0x100 + 4 * n);
    }
    for n in 0..lines / 4 {
        saved.gic_priority[n] = mmio::read(GICD + 0x400 + 4 * n);
        saved.gic_target[n] = mmio::read(GICD + 0x800 + 4 * n);
    }
    for (n, value) in saved.gic_config.iter_mut().enumerate().take(lines / 16) {
        *value = mmio::read(GICD + 0xC00 + 4 * n);
    }
    for (n, value) in saved.combiner.iter_mut().enumerate() {
        *value = mmio::read(soc::COMBINER_BASE + 0x10 * n);
    }

    // The pins hold what they are through the sleep: power-down state "previous", their pulls.
    for (bank, regs) in saved.gpio.iter().enumerate() {
        let base = gpio_bank(bank);
        mmio::write(base + GPIO_CONPDN, CONPDN_PREVIOUS);
        mmio::write(base + GPIO_PUDPDN, regs[2]);
    }
}

/// Every register [`prepare`], [`finish`] and [`set_dummy_state`] write, but the central
/// sequencer's configuration (the PMU sets it again on waking), to put back afterwards.
fn touched() -> impl Iterator<Item = usize> {
    DURATIONS
        .into_iter()
        .map(|(address, _)| address)
        .chain(L2_OPTION)
        .chain(LPI_MASK)
        .chain(LPI_NOC_MASK)
        .chain((0..8).map(core_option))
        .chain(FEED_OPTIONS)
        .chain([CENTRAL_SEQ_OPTION, IROM_DATA2, XXTI_SYS_PWR, NS_INFORM0, NS_INFORM1, WAKEUP_MASK, EINT_WAKEUP_MASK])
        .chain([NS_CPU_STATE, PMU_INFORM0, PMU_INFORM1, NS_DIRECTGO_FLAG, NS_DIRECTGO_ADDR])
        .chain(SPREAD.into_iter().map(|(address, _)| address))
        .chain(SLEEP_CONFIG.into_iter().map(|(offset, _)| PMU + offset as usize))
        .chain((0..3).flat_map(|n| [SEQ_TRANSITION + 4 * n, SEQ_COREBLK_TRANSITION + 4 * n]))
        .chain(CLKSRC_UNMASK)
        .chain([CLKGATE_IP_GSCL0])
}

/// How many [`touched`] gives, at most.
const TOUCHED: usize = 3 + 2 + 3 + 3 + 8 + 11 + 7 + 5 + SPREAD.len() + SLEEP_CONFIG.len() + 6 + CLKSRC_UNMASK.len() + 1;

/// Programs the PMU and the clocks for the sleep. Returns the PMU registers it set and their
/// values, to compare on waking.
fn prepare(wake: Wake) -> PmuSet {
    let mut set = PmuSet::new();
    let cluster = cpu::cluster();

    // exynos_pmu_init (the parts for sleep).
    for &(address, value) in DURATIONS.iter() {
        mmio::write(address, value);
    }
    for address in L2_OPTION {
        mmio::modify(address, USE_RETENTION, 0);
    }
    mmio::modify(LPI_MASK[0], 0, LPI_ATB);
    mmio::modify(ARM_COMMON_OPTION, 0, SKIP_DEACTIVATE_ACEACP_IN_PWDN);
    for n in 0..8 {
        mmio::modify(core_option(n), 0, USE_DELAYED_RESET_ASSERTION);
    }
    mmio::modify(ARM_COMMON_OPTION, 0, USE_DELAYED_RESET_ASSERTION);
    mmio::modify(KFC_COMMON_OPTION, 0, USE_DELAYED_RESET_ASSERTION);

    // PS_HOLD driven by the PMU, high (exynos_pmu_init): the pad's GPIO logic is in the TOP
    // block, which the sleep powers down; without this the PMIC sees PS_HOLD fall and turns
    // the phone off.
    mmio::modify(PS_HOLD_CONTROL, 0, PS_HOLD_OUTPUT_HIGH | PS_HOLD_EN);

    for (address, value) in SPREAD {
        mmio::write(address, value);
    }

    // exynos_pm_suspend.
    mmio::modify(CENTRAL_SEQ_CONFIGURATION, CENTRAL_LOWPWR_CFG, 0);
    mmio::write(CENTRAL_SEQ_OPTION, if cluster == 0 { ARM_USE_STANDBY_WFI0 } else { KFC_USE_STANDBY_WFI0 });

    // exynos_pm_prepare: exynos_sys_powerdown_conf(SYS_SLEEP).
    for address in (0..8).map(core_option).chain(FEED_OPTIONS) {
        mmio::modify(address, USE_SC_COUNTER, USE_SC_FEEDBACK);
    }
    mmio::write(IROM_DATA2, if cluster != 0 { 1 } else { 0 });
    for &(offset, value) in SLEEP_CONFIG.iter() {
        let address = PMU + offset as usize;
        mmio::write(address, u32::from(value));
        set.push(address, u32::from(value));
    }
    if mmio::read(PMU_DEBUG) & 1 == 0 {
        mmio::write(XXTI_SYS_PWR, 1);
        set.push(XXTI_SYS_PWR, 1);
    }
    for &(offset, value) in wake.overrides {
        let address = PMU + offset as usize;
        mmio::write(address, u32::from(value));
        set.replace(address, u32::from(value));
    }
    mmio::write(NS_INFORM1, if wake.restart { 0 } else { CHECK_SLEEP });
    mmio::write(NS_INFORM0, resume_address());
    mmio::write(NS_CPU_STATE, 0);
    mmio::write(PMU_INFORM0, resume_address());
    mmio::write(PMU_INFORM1, if wake.restart { 0 } else { CHECK_SLEEP });
    if wake.idle {
        mmio::write(CENTRAL_SEQ_OPTION, USE_STANDBY_WFI_ALL);
        for address in [NS_INFORM0, NS_INFORM1, PMU_INFORM0, PMU_INFORM1] {
            mmio::write(address, 0);
        }
        mmio::write(NS_DIRECTGO_ADDR, resume_address());
        mmio::write(NS_DIRECTGO_FLAG, CHECK_DIRECTGO);
        mmio::write(NS_CPU_STATE, C2_STATE);
    }
    for address in CLKSRC_UNMASK {
        mmio::write(address, u32::MAX);
    }
    mmio::modify(CLKGATE_IP_GSCL0, 0, CLKGATE_GSCALER0_3);

    // s3c_pm_arch_prepare_irqs.
    let int_mask = if wake.soc_rtc { !0b110 } else { u32::MAX };
    mmio::write(WAKEUP_MASK, int_mask);
    mmio::write(EINT_WAKEUP_MASK, !wake.eints);
    set
}

/// `EXYNOS_PS_HOLD_CONTROL` and its `PS_HOLD_EN`, `PS_HOLD_OUTPUT_HIGH` (`regs-pmu.h:141-143`).
const PS_HOLD_CONTROL: usize = PMU + 0x330C;
const PS_HOLD_EN: u32 = 1 << 31;
const PS_HOLD_OUTPUT_HIGH: u32 = 3 << 8;

/// The PMU registers set for the sleep.
struct PmuSet {
    entries: [(usize, u32); SLEEP_CONFIG.len() + 1],
    len: usize,
}

impl PmuSet {
    const fn new() -> Self {
        Self { entries: [(0, 0); SLEEP_CONFIG.len() + 1], len: 0 }
    }

    fn push(&mut self, address: usize, value: u32) {
        self.entries[self.len] = (address, value);
        self.len += 1;
    }

    /// Another value for a register already in the set.
    fn replace(&mut self, address: usize, value: u32) {
        for entry in self.entries[..self.len].iter_mut().filter(|entry| entry.0 == address) {
            entry.1 = value;
        }
    }

    fn iter(&self) -> core::slice::Iter<'_, (usize, u32)> {
        self.entries[..self.len].iter()
    }
}

/// The last steps, after the context is saved (`exynos_cpu_suspend`). Returns only if the
/// firmware returns from `SMC_CMD_SLEEP`.
extern "C" fn finish(_context: *mut Context) {
    // Everything written so far, the context included, goes to DRAM: the caches lose their
    // power. What this function writes afterwards (its stack) is not needed on resume.
    mmu::flush_dcache_all();
    lpi_mask(true);
    mmio::write(INFORM2, INFORM2_SLEEP);
    set_dummy_state(true);
    // SAFETY: `exynos_cpu_suspend`'s call; the firmware puts the chip to sleep and does not
    // return, or returns at once on an early wake-up.
    let answer = unsafe { smc::call(SMC_CMD_SLEEP, [0, 0, 0]) };
    // SAFETY: IRQs masked, the one user of the state (`enter`).
    unsafe { (*STATE.0.get()).smc_answer = answer };
}

/// The last steps of the idle way down (`idle_finisher`). Returns only if the firmware does.
extern "C" fn finish_idle(_context: *mut Context) {
    mmu::flush_dcache_all();
    // SAFETY: `idle_finisher`'s calls: the firmware keeps this core's secure state, then takes
    // the cluster down and does not return, or returns on an early wake-up.
    let answer = unsafe {
        smc::call(SMC_CMD_SAVE, [OP_TYPE_CORE, SMC_POWERSTATE_IDLE, 0]);
        smc::call(SMC_CMD_SHUTDOWN, [OP_TYPE_CLUSTER, SMC_POWERSTATE_IDLE, 0])
    };
    // SAFETY: IRQs masked, the one user of the state (`enter`).
    unsafe { (*STATE.0.get()).smc_answer = answer };
}

/// `exynos_lpi_mask_ctrl`.
fn lpi_mask(on: bool) {
    let (masks, noc) = if on {
        ([u32::MAX, u32::MAX, 0xFFFF_FFFC], [u32::MAX; 3])
    } else {
        ([LPI_ATB, 0x30, 0], [0; 3])
    };
    for (address, value) in LPI_MASK.into_iter().zip(masks) {
        mmio::write(address, value);
    }
    for (address, value) in LPI_NOC_MASK.into_iter().zip(noc) {
        mmio::write(address, value);
    }
}

/// `exynos_set_dummy_state`.
fn set_dummy_state(on: bool) {
    let transitions: [u32; 3] = if on { [0x8080_008B, 0x8090_0081, 0x808A_0091] } else { [0; 3] };
    for (n, value) in transitions.into_iter().enumerate() {
        mmio::write(SEQ_TRANSITION + 4 * n, value);
        mmio::write(SEQ_COREBLK_TRANSITION + 4 * n, value);
    }
    let memory = if on { 0 } else { 3 };
    for offset in [0x11C0, 0x11C8, 0x11CC, 0x11D0, 0x11D4, 0x11D8] {
        mmio::write(PMU + offset, memory);
    }
}

/// Puts back what [`save`] kept, noting what differed; the pads let go after a sleep.
fn restore(saved: &Saved, lines: usize, report: &mut Report, resumed: bool) {
    // The clocks first: the UART, the GPIOs' and the GIC's buses need theirs.
    for (&value, &offset) in saved.clocks.iter().zip(CLOCKS.iter()) {
        let address = CMU + offset as usize;
        let now = mmio::read(address);
        report.clocks.note(address, value, now);
        if now != value && (0x1_0000..0x2_0000).contains(&offset) {
            mmio::write(address, value);
        }
    }
    for (&value, &offset) in saved.plls.iter().zip(PLLS.iter()) {
        let address = CMU + offset as usize;
        report.plls.note(address, value, mmio::read(address));
    }
    for (bank, regs) in saved.gpio.iter().enumerate() {
        let base = gpio_bank(bank);
        for (index, &value) in regs.iter().enumerate() {
            let address = base + 4 * index;
            let now = mmio::read(address);
            // CONPDN and PUDPDN were changed for the sleep: compare the others.
            if index < 4 {
                report.gpio.note(address, value, now);
            }
        }
        // DAT before CON, so an output comes up at its level.
        mmio::write(base + 0x4, regs[1]);
        mmio::write(base, regs[0]);
        for (index, &value) in regs.iter().enumerate().skip(2) {
            mmio::write(base + 4 * index, value);
        }
    }
    let uart = console::uart().id().base();
    for (&value, &offset) in saved.uart.iter().zip(UART_REGS.iter()) {
        let now = mmio::read(uart + offset);
        report.uart.note(uart + offset, value, now);
        if now != value {
            mmio::write(uart + offset, value);
        }
    }
    if resumed {
        for address in PAD_RETENTION {
            mmio::write(address, PAD_RELEASE);
        }
    }

    // The GIC, its distributor off while it is set.
    report.gic.note(GICD, saved.gicd_ctlr, mmio::read(GICD));
    mmio::write(GICD, 0);
    for n in 0..lines / 16 {
        let address = GICD + 0xC00 + 4 * n;
        report.gic.note(address, saved.gic_config[n], mmio::read(address));
        mmio::write(address, saved.gic_config[n]);
    }
    for n in 0..lines / 4 {
        let priority = GICD + 0x400 + 4 * n;
        report.gic.note(priority, saved.gic_priority[n], mmio::read(priority));
        mmio::write(priority, saved.gic_priority[n]);
        // The first eight words (SGIs and PPIs) are read only.
        if n >= 8 {
            let target = GICD + 0x800 + 4 * n;
            report.gic.note(target, saved.gic_target[n], mmio::read(target));
            mmio::write(target, saved.gic_target[n]);
        }
    }
    for n in 0..lines / 32 {
        let address = GICD + 0x100 + 4 * n;
        report.gic.note(address, saved.gic_enable[n], mmio::read(address));
        mmio::write(GICD + 0x180 + 4 * n, !saved.gic_enable[n]);
        mmio::write(address, saved.gic_enable[n]);
    }
    report.gic.note(GICC + 0x04, saved.gicc_pmr, mmio::read(GICC + 0x04));
    mmio::write(GICC + 0x04, saved.gicc_pmr);
    report.gic.note(GICC, saved.gicc_ctlr, mmio::read(GICC));
    mmio::write(GICC, saved.gicc_ctlr);
    mmio::write(GICD, saved.gicd_ctlr);

    for (n, &value) in saved.combiner.iter().enumerate() {
        let address = soc::COMBINER_BASE + 0x10 * n;
        report.combiner.note(address, value, mmio::read(address));
        mmio::write(address + 0x4, !value);
        mmio::write(address, value);
    }
}
