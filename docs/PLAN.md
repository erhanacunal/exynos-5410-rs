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
