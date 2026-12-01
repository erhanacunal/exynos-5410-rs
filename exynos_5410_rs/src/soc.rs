//! Exynos 5410 physical base addresses and fixed facts, kept in one place.
//!
//! Paths are relative to the vendor kernel, `android_kernel_samsung_exynos5410/arch/arm/`;
//! `map.h` is `mach-exynos/include/mach/map.h`, `irqs.h` its neighbour.

use crate::drivers::uart::UartId;

/// Chip ID block: product ID and revision. `map.h:67` `EXYNOS_PA_CHIPID`.
pub const CHIPID_BASE: usize = 0x1000_0000;
/// Clock management unit. `map.h:78` `EXYNOS5_PA_CMU`; `mach-exynos/common.c` maps 192 KiB.
pub const CMU_BASE: usize = 0x1001_0000;
/// Power management unit. `map.h:75` `EXYNOS5_PA_PMU`.
pub const PMU_BASE: usize = 0x1004_0000;
/// Multi-core timer. `map.h:81` `EXYNOS5_PA_SYSTIMER`, driven by `mach-exynos/mct.c`.
pub const MCT_BASE: usize = 0x101C_0000;
/// Watchdog. `map.h:84` `EXYNOS5_PA_WATCHDOG`.
pub const WDT_BASE: usize = 0x101D_0000;
/// Interrupt combiner. `map.h:99` `EXYNOS5_PA_COMBINER`.
pub const COMBINER_BASE: usize = 0x1044_0000;
/// GIC distributor (GIC-400). `map.h:104` `EXYNOS5_PA_GIC_DIST`.
pub const GIC_DIST_BASE: usize = 0x1048_1000;
/// GIC CPU interface. `map.h:103` `EXYNOS5_PA_GIC_CPU`. Banked per core: `common.c`
/// `exynos5_init_irq` calls `gic_init` without a per-CPU offset, unlike the Exynos 4412.
pub const GIC_CPU_BASE: usize = 0x1048_2000;
/// CCI-400, the interconnect that keeps the two clusters coherent. `map.h:166` `EXYNOS5_PA_CCI`.
/// Not readable from the Non-secure side: see [`kfc::state`](crate::kfc::state).
pub const CCI_BASE: usize = 0x10D2_0000;

/// System registers ("SYSCON" in the vendor kernel, mapped at `S3C_VA_SYS`). `map.h:70`
/// `EXYNOS5_PA_SYSCON` is 0x10050100, but `common.c:280` maps it by page frame, so the kernel's
/// offsets count from 0x10050000.
pub const SYSREG_BASE: usize = 0x1005_0000;
/// Display path selection of the DISP1 block: FIMD straight to the DSI master, or through
/// mDNIe. `mach-exynos/board-universal5410-display.c` `exynos_fimd_gpio_setup_24bpp`,
/// `S3C_VA_SYS + 0x0214`.
pub const DISP1BLK_CFG: usize = SYSREG_BASE + 0x214;
/// Display controller of the DISP1 block (FIMD v8, "EXYNOS5_813"). `map.h:242` `EXYNOS5_PA_FIMD1`.
pub const FIMD1_BASE: usize = 0x1440_0000;
/// IELCD, which takes the picture back from mDNIe and passes it to the DSI master when mDNIe is
/// in the path. `plat-samsung/include/plat/regs-ielcd.h:16` `S3C_IELCD_PHY_BASE`.
pub const IELCD_BASE: usize = 0x1444_0000;
/// MIPI DSI master of the DISP1 block, which drives the panel. `map.h:245` `EXYNOS5_PA_DSIM1`.
pub const DSIM1_BASE: usize = 0x1450_0000;
/// mDNIe, the image enhancer between FIMD and the DSI master when selected.
/// `plat-samsung/include/plat/regs-mdnie.h:16` `S3C_MDNIE_PHY_BASE`.
pub const MDNIE_BASE: usize = 0x1452_0000;

/// HS-I2C channels 0 to 3: `map.h:328` `EXYNOS5410_PA_HSIIC(x)`, 0x10000 apart.
pub const HSI2C_BASES: [usize; 4] = [0x12CA_0000, 0x12CB_0000, 0x12CC_0000, 0x12CD_0000];
/// The S2MPS11 PMIC: HS-I2C1, 7-bit address 0x66 (`board-universal5410-pmic-sec.c:859`,
/// `0xCC >> 1`; `board-universal5410-power.c:174-186`, bus 5 = `exynos5-hs-i2c.1`).
pub const PMIC_I2C: usize = 1;
/// See [`PMIC_I2C`].
pub const PMIC_ADDRESS: u8 = 0x66;

/// The PowerVR SGX544MP3's registers, 128 KiB. `drivers/gpu/pvr/services4/system/exynos5410/
/// sysconfig.c:49-50` `SGX544_BASEADDR`, `SGX_REG_SIZE`.
pub const SGX_BASE: usize = 0x1180_0000;
/// GIC interrupt ID of the SGX: `irqs.h:312` `EXYNOS5_GPU_IRQ_NUMBER` = SPI 117, straight to the
/// GIC (`sysconfig.c` `SGX544_IRQ`).
pub const SGX_IRQ: u16 = 32 + 117;
/// DesignWare MMC channel 0, the eMMC. `map.h:258` `EXYNOS5_PA_HSMMC(0)` (the 5410's DW MMC
/// channels take the HSMMC addresses, `dev-dwmci.c:192` `S3C_PA_HSMMC##_channel`).
pub const MMC0_BASE: usize = 0x1220_0000;

/// PWM timers 0 to 4. `map.h:341` `EXYNOS5_PA_TIMER`; clocked from `aclk_66`, gated in
/// `CLKGATE_IP_PERIC` bit 24 (`clock-exynos5410.c`, "timers").
pub const PWM_BASE: usize = 0x12DD_0000;

/// SPI channel 2, the audio codec's control bus. `map.h:161` `EXYNOS5_PA_SPI2`; bus clock
/// `aclk_66` gated in `CLKGATE_IP_PERIC` bit 18, serial clock `sclk_spi2`
/// (`clock-exynos5410.c`).
pub const SPI2_BASE: usize = 0x12D4_0000;

/// UART0 to UART3: `map.h:553-556` `EXYNOS5_PA_UART0`..`3`, 0x10000 apart (`map.h:22`).
pub const UART_BASES: [usize; 4] = [0x12C0_0000, 0x12C1_0000, 0x12C2_0000, 0x12C3_0000];
/// UART2, the console: `CONFIG_S3C_LOWLEVEL_UART_PORT=2` and `console=ttySAC2,115200n8` in the
/// stock boot image's command line.
pub const UART2_BASE: usize = UART_BASES[2];
/// GIC interrupt ID of UART0; UART1-3 follow. `irqs.h:233-236` `EXYNOS5_IRQ_UART0` = SPI 51.
pub const UART0_IRQ: u16 = 32 + 51;

/// GPIO block "right top", which holds the GPX banks. `map.h:234` `EXYNOS5410_PA_GPIO_RT`.
pub const GPIO_RT_BASE: usize = 0x1340_0000;
/// GPIO block "left bottom". `map.h:233` `EXYNOS5410_PA_GPIO_LB`.
pub const GPIO_LB_BASE: usize = 0x1400_0000;
/// GPIO block of the C2C pins. `map.h:235` `EXYNOS5410_PA_GPIO_C2C`.
pub const GPIO_C2C_BASE: usize = 0x10D1_0000;
/// The audio subsystem's internal RAM, the SRP DSP's memory and I2S0's IDMA buffer
/// (`clock-audss.c` `EXYNOS_PA_AUDSS_INTMEM`; `dev-audio.c` puts the IDMA buffer at +4,
/// `idma.h` lets it grow to 160 KiB). Mapped as Device: 32-bit accesses.
pub const AUDSS_RAM_BASE: usize = 0x0300_0000;
/// The audio subsystem's clock controller (`ASS_CLK_SRC`, `_DIV`, `_GATE`). `map.h`
/// `EXYNOS_PA_AUDSS`.
pub const AUDSS_BASE: usize = 0x0381_0000;
/// I2S0, in the audio subsystem. `map.h` `EXYNOS5_PA_I2S0`.
pub const I2S0_BASE: usize = 0x0383_0000;
/// GPIO block of the audio subsystem. `map.h:236` `EXYNOS5410_PA_GPIO_AUDIO`.
pub const GPIO_AUDIO_BASE: usize = 0x0386_0000;
/// GPX0, the first of the four wake-up banks, 0x20 apart: `drivers/gpio/gpio-samsung.c:3865`,
/// `gpx_base = gpio_base2 + 0xC00`.
pub const GPX0_BASE: usize = GPIO_RT_BASE + 0xC00;

/// Internal SRAM. `map.h:30` `EXYNOS5_PA_SYSRAM`.
pub const SYSRAM_BASE: usize = 0x0202_0000;
/// The Non-secure page of SYSRAM, shared with the secure firmware: the boot address of
/// secondary cores is at +0x1C (`mach-exynos/platsmp.c:288`, the TrustZone case).
/// `map.h:32` `EXYNOS5410_PA_SYSRAM_NS`.
pub const SYSRAM_NS_BASE: usize = 0x0207_3000;

/// First byte of DRAM: `Makefile.boot` `zreladdr-y = 0x40008000`, `params_phys-y = 0x40000100`.
pub const DRAM_BASE: usize = 0x4000_0000;
/// DRAM of the GT-I9500: 2 GiB. The bootloader's ATAGS give the ranges Linux may use
/// ([`atags`](crate::atags)); the rest belongs to the secure world or the bootloader.
pub const DRAM_SIZE: usize = 0x8000_0000;
/// End of the DRAM the Non-secure world may use. Measured: SBOOT's ATAGS give four banks,
/// `0x40000000..0xBFD00000`; the top 3 MiB are not Linux's (the secure world's, presumably),
/// so [`mmu`](crate::mmu) leaves them unmapped.
pub const DRAM_NS_END: usize = 0xBFD0_0000;
/// The machine type SBOOT passes in `r1`. Measured: 0x270F (9999).
pub const MACHINE_TYPE: u32 = 0x270F;
/// The bootloader's framebuffer, still scanned out by the display controller when the image
/// starts: `s3cfb.bootloaderfb=0x67000000` on the stock command line. Writing there shows.
pub const BOOTLOADER_FB: usize = 0x6700_0000;

/// Input clock of the PLLs and of the MCT: `mach-universal5410.c:465-466`, 24 MHz on both
/// `xusbxti` and `xxti`; `mct.c:493` clocks the MCT from `xtal`.
pub const FIN_HZ: u32 = 24_000_000;
/// Rate of the MCT global counter.
pub const MCT_CLOCK_HZ: u32 = FIN_HZ;
/// GIC interrupt ID of the MCT local timer of core 0; cores 1-3 follow. `irqs.h:315-318`
/// `EXYNOS5_IRQ_MCT_L0`..`L3` = SPI 120-123; `mct.c:515-517` uses SPIs on this SoC.
pub const MCT_LOCAL0_IRQ: u16 = 32 + 120;
/// The MCT's comparator 0, `irqs.h:435` `EXYNOS5_IRQ_MCT_G0`: combiner group 23, source 3. The
/// group also carries EINT0 (source 0) and the 3AA's System MMU (6, 7).
pub const MCT_G0_COMBINER: (u8, u8) = (23, 3);
/// GIC interrupt ID of [`MCT_G0_COMBINER`]'s group.
pub const MCT_G0_IRQ: u16 = 32 + MCT_G0_COMBINER.0 as u16;
/// GIC interrupt ID of the watchdog. `irqs.h:222` `EXYNOS5_IRQ_WDT` = SPI 42.
pub const WDT_IRQ: u16 = 32 + 42;

/// Cores per cluster, and the cores this crate runs on: those of the boot cluster.
/// `platsmp.c:255` `ncores = 4`. `link.x` reserves this many stack blocks.
pub const CPU_COUNT: usize = 4;

/// UART used by [`console`](crate::console) unless the application selects another.
pub const DEFAULT_CONSOLE_UART: UartId = UartId::Uart2;
