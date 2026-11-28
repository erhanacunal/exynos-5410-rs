//! Calls into the secure monitor, as the vendor kernel's `mach-exynos/smc.S` `exynos_smc` makes
//! them: `smc #0` with the command in `r0` and three arguments in `r1`-`r3`; the result comes
//! back in `r0`. Command numbers: `mach-exynos/include/mach/smc.h`.
//!
//! Nothing in this crate needs one so far: on the Exynos 5410, unlike the 4412, the vendor
//! kernel starts secondary cores without an SMC (`platsmp.c:216-222`). They are here for
//! experiments; the firmware's answer to an unknown command is not documented.

use core::arch::asm;

/// `SMC_CMD_INFO`.
pub const CMD_INFO: u32 = -2i32 as u32;
/// `SMC_CMD_CPU1BOOT`.
pub const CMD_CPU1BOOT: u32 = -4i32 as u32;
/// `SMC_CMD_REG`: read or write a CP15 register or an SFR on the secure side.
pub const CMD_REG: u32 = -101i32 as u32;
/// `SMC_REG_CLASS_SFR_R`, with `CMD_REG`: `smc.h` `SMC_REG_ID_SFR_R(addr)`.
pub const REG_CLASS_SFR_R: u32 = 0x3 << 30;

/// Calls the monitor with `cmd` and `args`, returning its `r0`.
///
/// # Safety
///
/// The secure firmware may do anything on a command, including changing state this program
/// relies on. Only call commands whose effect is known.
pub unsafe fn call(cmd: u32, args: [u32; 3]) -> u32 {
    let result: u32;
    // SAFETY: the caller vouches for the command. The monitor preserves r4-r12 and the stack
    // as the vendor kernel relies on (`smc.S` saves only lr); r1-r3 are clobbered.
    unsafe {
        asm!(
            "dmb",
            "smc #0",
            "dmb",
            inout("r0") cmd => result,
            inout("r1") args[0] => _,
            inout("r2") args[1] => _,
            inout("r3") args[2] => _,
            options(nostack),
        );
    }
    result
}

/// Reads an SFR at `address` through the monitor (`exynos_smc_readsfr`): the value, or the
/// monitor's error code.
///
/// # Safety
///
/// As [`call`].
pub unsafe fn read_sfr(address: u32) -> Result<u32, u32> {
    let (r0, r1, value): (u32, u32, u32);
    // SAFETY: as in `call`. `smc.S:exynos_smc_readsfr`: the value comes back in r2, and the
    // status in r0, or in r1 when the monitor left r0 at the command.
    unsafe {
        asm!(
            "dmb",
            "smc #0",
            "dmb",
            inout("r0") CMD_REG => r0,
            inout("r1") (address >> 2) | REG_CLASS_SFR_R => r1,
            inout("r2") 0u32 => value,
            inout("r3") 0u32 => _,
            options(nostack),
        );
    }
    let status = if r0 == CMD_REG { r1 } else { r0 };
    if status == 0 { Ok(value) } else { Err(status) }
}
