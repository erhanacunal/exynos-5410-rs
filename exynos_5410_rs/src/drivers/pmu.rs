//! Power management unit: restart (also into the phone's download mode), power off, and the
//! per-core power controls [`smp`](crate::smp) uses.
//!
//! Offsets: vendor kernel `mach-exynos/include/mach/regs-pmu.h`; the restart protocol of
//! Samsung's bootloader: `mach-exynos/sec-reboot.c`.

use crate::drivers::mct::Mct;
use crate::{console, cpu, mmio, soc};

/// `regs-pmu.h:30` `EXYNOS_SWRESET`: writing 1 resets the chip (`common.c:459`
/// `exynos5_restart`).
const SWRESET: usize = soc::PMU_BASE + 0x0400;
/// `regs-pmu.h:76-83` `EXYNOS_INFORM0`..`7`: kept across a software reset.
const INFORM0: usize = soc::PMU_BASE + 0x0800;
/// `regs-pmu.h:86` `EXYNOS_PMU_SPARE2`.
const PMU_SPARE2: usize = soc::PMU_BASE + 0x0908;
/// `regs-pmu.h:141-143` `EXYNOS_PS_HOLD_CONTROL`: bit 8 drives PS_HOLD high, which keeps the
/// PMIC on.
const PS_HOLD_CONTROL: usize = soc::PMU_BASE + 0x330C;
const PS_HOLD_OUTPUT_HIGH: u32 = 1 << 8;

/// `sec-reboot.c:69`: in INFORM2, "Don't enter lpm mode" (the charging screen) after the reset.
const INFORM2_NO_LPM: u32 = 0x1234_5678;
/// `sec-reboot.c:52` `REBOOT_MODE_PREFIX`, in INFORM3 with the mode in the low bits.
const REBOOT_MODE_PREFIX: u32 = 0x1234_5670;

/// Where the bootloader goes after [`restart`]: `sec-reboot.c:53-60`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum BootMode {
    /// A normal boot of the BOOT partition.
    Normal = 0,
    /// Download mode ("Odin mode"), where Odin or Heimdall can write the partitions.
    Download = 1,
    /// Upload mode (the RAM dump of a crash).
    Upload = 2,
    /// The RECOVERY partition.
    Recovery = 4,
}

/// `regs-pmu.h:95` `EXYNOS_PMU_DEBUG`: the `XCLKOUT` pin's source in bits 8-12
/// (`clock-exynos5410.c` `exynos5_clk_clkout`) and its disable in bit 0
/// (`exynos5_clk_clkout_ctrl` clears it to enable).
const PMU_DEBUG: usize = soc::PMU_BASE + 0x0A00;
const CLKOUT_SOURCE_SHIFT: u32 = 8;
const CLKOUT_SOURCE_MASK: u32 = 0x1F << CLKOUT_SOURCE_SHIFT;
const CLKOUT_DISABLE: u32 = 1 << 0;
/// The crystal, XXTI, as `CLKOUT`'s source (`exynos5_clkset_clk_clkout_list[16]`); the other
/// sources are "for debugging".
pub const CLKOUT_XXTI: u32 = 16;

/// `PMU_DEBUG` as read: the `CLKOUT` pin's source (bits 8-12) and whether it is off (bit 0).
pub fn clkout() -> u32 {
    mmio::read(PMU_DEBUG)
}

/// Sends `source` (a `PMU_DEBUG` source number, [`CLKOUT_XXTI`]) out on the `CLKOUT` pin, or
/// turns the pin's clock off with `None`. `mach-exynos5-audio.c` sets the crystal there as the
/// audio codec's master clock (`exynos5_audio_setup_clocks`, `exynos5_audio_set_mclk`).
pub fn set_clkout(source: Option<u32>) {
    match source {
        Some(source) => mmio::modify(
            PMU_DEBUG,
            CLKOUT_SOURCE_MASK | CLKOUT_DISABLE,
            (source << CLKOUT_SOURCE_SHIFT) & CLKOUT_SOURCE_MASK,
        ),
        None => mmio::modify(PMU_DEBUG, 0, CLKOUT_DISABLE),
    }
}

/// The INFORM register `n` (0 to 7).
pub fn inform(n: usize) -> u32 {
    assert!(n < 8);
    mmio::read(INFORM0 + 4 * n)
}

/// Restarts the chip into `mode`, as the vendor kernel's `sec_reboot` and `exynos5_restart`
/// do. The console is flushed first.
pub fn restart(mode: BootMode) -> ! {
    console::flush();
    cpu::disable_irq();
    set_boot_mode(mode);
    mmio::write(SWRESET, 1);
    cpu::halt()
}

/// Tells the bootloader where to go after the next reset, without the charging screen; for a
/// reset that comes from elsewhere, the [`wdt`](crate::drivers::wdt) for one.
pub fn set_boot_mode(mode: BootMode) {
    mmio::write(INFORM0 + 4 * 2, INFORM2_NO_LPM);
    mmio::write(INFORM0 + 4 * 3, REBOOT_MODE_PREFIX | mode as u32);
}

/// Powers the phone off by releasing PS_HOLD, as `sec-reboot.c:39` does. With a charger
/// plugged in, the bootloader may start again into its charging screen.
pub fn power_off() -> ! {
    console::flush();
    cpu::disable_irq();
    mmio::write(INFORM0 + 4 * 2, 0);
    mmio::modify(PS_HOLD_CONTROL, PS_HOLD_OUTPUT_HIGH, 0);
    cpu::halt()
}

/// `regs-pmu.h:108-110`: `EXYNOS_ARM_CORE_CONFIGURATION(n)` = PMU + 0x2000 + 0x80 * n, its
/// status 4 bytes above. Eight of them: two clusters of four.
pub(crate) const fn core_config(index: usize) -> usize {
    soc::PMU_BASE + 0x2000 + 0x80 * index
}

/// `regs-pmu.h:110` `EXYNOS_CORE_LOCAL_PWR_EN`.
pub(crate) const CORE_LOCAL_PWR_EN: u32 = 3;

/// The PMU's index (0 to 7) of core `cpu` of cluster `cluster`.
///
/// From `platsmp.c:282-295` and `bL_control.c:91-106`: from chip revision 1.0 on, the cores of
/// MPIDR cluster 0 are PMU cores 0-3 and those of cluster 1 PMU cores 4-7; before it, the other
/// way round.
pub fn core_index(cluster: usize, cpu: usize, chip_revision: u8) -> usize {
    let second_half = if chip_revision >= crate::chipid::REV_1_0 { cluster != 0 } else { cluster == 0 };
    cpu + if second_half { 4 } else { 0 }
}

/// The raw configuration register of PMU core `index`: [`CORE_LOCAL_PWR_EN`] while it is meant
/// to have power.
pub fn core_power_config(index: usize) -> u32 {
    assert!(index < 8);
    mmio::read(core_config(index))
}

/// The raw status register of PMU core `index`; bits 1:0 both set when it is powered.
pub fn core_power_status(index: usize) -> u32 {
    assert!(index < 8);
    mmio::read(core_config(index) + 4)
}

/// The option register of PMU core `index` (`EXYNOS_ARM_CORE_OPTION`, 8 above its
/// configuration): bit 1 `USE_SC_FEEDBACK`, 0 `USE_SC_COUNTER`, 12
/// `USE_DELAYED_RESET_ASSERTION`, 16 `USE_STANDBYWFI`.
pub fn core_power_option(index: usize) -> u32 {
    assert!(index < 8);
    mmio::read(core_config(index) + 8)
}

/// Asks the PMU to power PMU core `index` up.
pub(crate) fn core_power_on(index: usize) {
    mmio::write(core_config(index), CORE_LOCAL_PWR_EN);
}

/// Asks the PMU to take PMU core `index`'s power away.
pub(crate) fn core_power_off(index: usize) {
    mmio::write(core_config(index), 0);
}

/// `EXYNOS_PMU_SPARE2`, which the secure firmware sets when a core of cluster 1 may be reset
/// (`platsmp.c:149-150`).
pub(crate) fn spare2() -> u32 {
    mmio::read(PMU_SPARE2)
}

/// Writes `EXYNOS_SWRESET` with the bits of `platsmp.c:152-154` for core `cpu`: its core and
/// debug resets.
pub(crate) fn reset_core(cpu: usize) {
    mmio::write(SWRESET, ((1 << 20) | (1 << 8)) << cpu);
}

/// The local power domains, their configuration registers from the PMU's base (`regs-pmu.h`,
/// `EXYNOS5410_*_CONFIGURATION`; the status 4 above).
const DOMAINS: [usize; 7] = [
    0x4000, // GSCL
    0x4020, // ISP
    0x4060, // MFC
    0x4080, // G3D
    0x40A0, // DISP0
    0x40C0, // DISP1
    0x40E0, // MAU
];
const DOMAIN_MAU: usize = 6;
/// `EXYNOS_INT_LOCAL_PWR_EN`.
const DOMAIN_PWR_EN: u32 = 7;
/// `exynos_pd_power` waits 1 ms.
const DOMAIN_TIMEOUT_US: u64 = 10_000;
/// `EXYNOS5_PAD_RETENTION_MAU_SYS_PWR_REG`, `EXYNOS_PAD_RET_MAUDIO_OPTION`: the audio pads hold
/// while MAU is off, and are let go after it.
const PAD_RETENTION_MAU_SYS_PWR: usize = soc::PMU_BASE + 0x1204;
const PAD_RET_MAUDIO_OPTION: usize = soc::PMU_BASE + 0x3028;
const PAD_RELEASE: u32 = 1 << 28;

fn set_domain(n: usize, on: bool) -> bool {
    let configuration = soc::PMU_BASE + DOMAINS[n];
    let want = if on { DOMAIN_PWR_EN } else { 0 };
    if n == DOMAIN_MAU && !on {
        mmio::write(PAD_RETENTION_MAU_SYS_PWR, 0);
    }
    mmio::write(configuration, want);
    let mct = Mct::new();
    let begin = mct.micros();
    while mmio::read(configuration + 4) & DOMAIN_PWR_EN != want {
        if mct.micros() - begin > DOMAIN_TIMEOUT_US {
            return false;
        }
    }
    if n == DOMAIN_MAU && on {
        mmio::write(PAD_RET_MAUDIO_OPTION, PAD_RELEASE);
    }
    true
}

/// Turns off every local power domain that is on (GSCL, ISP, MFC, G3D, DISP0, DISP1, MAU, bits
/// 0 to 6). Returns those it turned off, and those still on after 10 ms.
pub(crate) fn domains_off() -> (u8, u8) {
    let (mut off, mut still_on) = (0, 0);
    for (n, offset) in DOMAINS.into_iter().enumerate() {
        if mmio::read(soc::PMU_BASE + offset + 4) & DOMAIN_PWR_EN == 0 {
            continue;
        }
        off |= 1 << n;
        if !set_domain(n, false) {
            still_on |= 1 << n;
        }
    }
    (off, still_on)
}

/// Turns the domains of `mask` on again; their blocks are as after a reset. Returns those that
/// did not come on.
pub(crate) fn domains_on(mask: u8) -> u8 {
    (0..DOMAINS.len()).filter(|n| mask & (1 << n) != 0 && !set_domain(*n, true)).fold(0, |failed, n| failed | 1 << n)
}
