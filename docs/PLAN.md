# Plan

What comes next, in order. Take the first item that is not done; when it is done (measured on
the phone, written up in the README's [Measured](../README.md#measured) section), mark it here and
move on. Each item lists where to start in the vendor kernel
(`android_kernel_samsung_exynos5410`, config `lineageos_ja3gxx_defconfig`, board
`mach-exynos/board-universal5410-*.c`, GPIO header `gpio-exynos5410-3g-rev00.h`).

How each step has gone so far: read the kernel's board file and driver, write the driver in
`exynos_5410_rs/src/drivers/`, a test application that prints what it reads (state as the
bootloader left it first, then after our own setup) and has keys for each action, run it with
`.\make.ps1 send -App <app> -Port COM8 -Monitor`, read `uart.log`, fix, record the results.

## Next

1. **Vibration motor.** Feedback for keys and touches.
   - Config: `CONFIG_VIBETONZ`, `CONFIG_MOTOR_DRV_MAX77803`: the motor driver is in the
     MAX77803 (the charger/MUIC/haptic companion chip), not the S2MPS11.
   - Start: `mach-exynos/board-universal5410-vibrator.c`, `board-universal5410-mfd.c` (the
     MAX77803's I2C bus, address, interrupt), `drivers/motor/` (`max77803_haptic.c`,
     `tspdrv.c`): enable and PWM (which PWM timer, its clock, duty).
   - Likely needs: a bus driver for the MAX77803 (check whether it is a hardware I2C channel,
     `drivers::i2c` covers I2C0-7, or bit-banged, `drivers::i2c_gpio`), and the PWM timer.
   - Test app: keys for short, long and a pattern; then an option in `input_test` to buzz on
     touch down.

2. **Battery and charging.** Charge level, voltage, whether a charger is connected.
   - Config: `CONFIG_FUELGAUGE_MAX17048`, `CONFIG_CHARGER_MAX77803`, `CONFIG_BATTERY_SAMSUNG`.
   - Start: `mach-exynos/board-universal5410-battery.c` (buses, addresses, the fuel gauge's
     platform data), `drivers/battery/max17048_fuelgauge.c` (state of charge and voltage
     registers, any calibration `RCOMP` it writes), `drivers/battery/max77803_charger.c`
     (charger status; read only at first, write nothing that changes charging).
   - Note: the battery is on a cable now; the readings still apply.
   - Test app: print state of charge, voltage, charger state every few seconds.

3. **eMMC read.** Load data for the other project (assets, configuration).
   - Config: `CONFIG_MMC_DW` (Synopsys DesignWare MMC, `dw_mmc`), `board-universal5410-mmc.c`
     (which channel is the eMMC, its bus width, clock, pins, the `exynos_dwmci` settings).
   - Start read-only, block reads only: card identification, then reading the first sectors
     and comparing with the dumps in `E:\repo\galaxy_s4` (read them, never write them).
   - Never write to the eMMC until reading is solid and the user agrees to it.

## Graphics: 2D first, the GPU as a research track

The UI should not wait for the GPU. Graphics in layers, each usable on its own:

1. **CPU drawing with NEON** into our framebuffer (fills, blits, alpha blending, glyphs): four
   Cortex-A15 cores at about 800 MHz, the caches on. Measure fill and blend rates for a full
   1080x1920 frame first; that sets what the UI can afford per frame.
2. **FIMD's hardware windows**: FIMD1 has five windows with per-window alpha and colour keys
   (`drivers::fimd` sets up window 2 only). Layers (background, content, cursor, overlays)
   composed by the display controller for free, each its own buffer.
3. **FIMG2D, the 2D engine** (`0x10850000`, `EXYNOS5_PA_FIMG2D`): blits, fills, scaling,
   rotation, alpha blending, ROPs. Its whole driver is in the kernel and GPL, no userspace
   blob: `drivers/media/video/exynos/fimg2d/` (`fimg2d4x_hw.c`, `fimg2d4x_blt.c`,
   `fimg2d_clk.c`; about 4900 lines). This is the realistic hardware acceleration.

**The PowerVR SGX544MP3** (`0x11800000`, `SGX544_BASEADDR`), what is known:

- The kernel half of the driver is in the tree and GPL: `drivers/gpu/pvr/` (about 120 000
  lines): register definitions (`services4/srvkm/hwdefs/sgx544defs.h`, `sgxdefs.h`,
  `sgxmpdefs.h`; built with `SGX_CORE_REV`, `SGX_FEATURE_MP_CORE_COUNT=3`), the GPU's MMU
  (`devices/sgx/mmu.c`), reset and power (`sgxreset.c`, `sgxpower.c`), this SoC's clocks,
  power domain and DVFS (`system/exynos5410/sec_*.c`), command submission to the GPU's
  firmware (`sgxkick.c`, `sgxtransfer.c`, the kernel CCB).
- What is not: the GPU runs a microkernel (firmware on its own shader cores), and it, the
  register init scripts and the EDM task registers come from userspace (`pvrsrvinit`, through
  `SGX_BRIDGE_INIT_INFO`; `sgxinit.c:211-293`). The command streams (tile accelerator and 3D
  control streams, parameter buffers) are built by the userspace blobs (`libsrv_um`,
  `libIMGegl`, `libGLESv2_POWERVR_SGX544_*`), and shaders by its compiler (`libusc`,
  `libglslcompiler`). None of that is in the eMMC dumps we have (no SYSTEM partition); it is in
  the stock firmware's SYSTEM image.
- The shader ISA (USSE2) is undocumented. The most reverse-engineered relative is the PS Vita's
  SGX543MP4+ (the same Series 5XT family): the Vita3K emulator decodes and translates USSE
  programs, and the Vita homebrew SDK has notes. Whether SGX544 encodes the same way needs
  checking against code from this phone. The kernel driver itself contains no shaders.
- Getting real shader binaries without writing a compiler: on the phone's stock Android,
  compile shaders and save them with `glGetProgramBinaryOES` (if the driver offers program
  binaries); or run the blob compiler on a PC under an ARM emulator. Either gives USSE code to
  study and to embed.

A full GPU driver is a reverse-engineering project of many months (mainline efforts for other
GPUs took teams years). Phases, each a stopping point:

- **G0 (days): wake it.** Power domain and clocks as `sec_control_pwr_clk.c` does, reset as
  `sgxreset.c`, read the core ID and revision registers (`EUR_CR_CORE_ID`,
  `EUR_CR_CORE_REVISION`) and the MP core count. Proves the register map and that the GPU is
  reachable from the Non-secure world.
- **G1 (weeks): look at real traffic.** Get the stock SYSTEM image (the user's choice where
  from), find `pvrsrvinit` and the microkernel in it, and the init scripts; on stock Android,
  dump compiled shaders. Decide from what is there whether G2 is worth it.
- **G2 (months): first triangle.** Microkernel loaded, MMU page tables, one kick of a hand-built
  control stream with harvested shaders.
- **G3: a usable 3D path.** Only if G2 succeeds.

## Open items, smaller

- HBM (400 nit): needs the panel's calibration at `0xC8` offset 72 (`s6e8fa0` and `aid`).
- Whether the ELVSS base (`0xB6`, second byte) reads the same after our own panel power-on as
  after SBOOT's (measured only after SBOOT: 0x0A).
- Power and heat: idle the other cores (they are SBOOT's), gate the clocks SBOOT leaves on that
  nothing uses, maybe lower the CPU clock. The phone gets warm in long tests; the user powers it
  off between them, so this waits.

## Done

- UART boot, console with key forwarding (`uart_boot`, `tools/uartboot.py`).
- CPU, caches, MMU, SMP start-up (`cpu_test`, `smp_test`).
- PMIC S2MPS11 over HS-I2C1 (`pmic_test`).
- Display: DSI, panel S6E8FA0, FIMD with our own buffer, brightness from the MTP, supplies off
  and on (`panel_test`, `fimd_test`, `drivers::display`).
- Touch screen, Synaptics RMI4 on I2C0 (`touch_test`).
- Touch keys, Cypress on a bit-banged bus (`touch_test`).
- Interrupts: GIC dispatch, combiner, GPIO interrupts, UART receive, MCT tick, `wfi` idling
  (`irq_test`).
- `input`: all input as one event queue from interrupts (`input_test`).
