# Bare-metal Rust for the Exynos 5410 (Galaxy S4 GT-I9500)

Bare-metal Rust on the Samsung Exynos 5410 (4 × Cortex-A15 + 4 × Cortex-A7), started by the
phone's own bootloader (Samsung SBOOT) from the BOOT partition, as it starts a Linux kernel.
`exynos_5410_rs` provides the runtime and the drivers; an application depends on it, supplies
a `memory.x` and writes `main`.

The reference for every address and register is the phone's vendor kernel,
`android_kernel_samsung_exynos5410` (Linux 3.4, `lineageos_ja3gxx_defconfig`); the sources
cite its files.

- `exynos_5410_rs/`: startup, exceptions, console, panic, `link.x`, and:
  - `cpu`: CP15 state, cluster / core / core type (A15 or A7), caches, generic timer, cycle counter
  - `mmu`: identity map, caches on (L1 + the cluster's L2), maintenance by address and by set/way
  - `smp`: starting cores 1-3 of the boot cluster through the secure firmware's pen
  - `smc`: calls into the secure monitor
  - `atags`: the bootloader's ATAGS (DRAM ranges, command line)
  - `chipid`, `drivers::{uart, mct, gic, gpio, pmu}` (PMU: restart, restart into download mode, power off)
- `hello_world/`: console echo
- `cpu_test/`: reports what SBOOT left (entry mode, load address, cluster, NSACR, caches, timers,
  ATAGS, PMU core states, keys), then turns the MMU on and measures memory
- `smp_test/`: starts cores 1-3 and checks an atomic counter shared by all four
- `uart_boot/`: stays in the BOOT partition and runs every new image from RAM, sent over the UART
- `tools/`: `uartboot.py` (sender), `mkbootimg.py` (boot image laid out as the stock one),
  `odintar.py` (Odin `.tar.md5`)

**Status: nothing here has run on the phone yet.** The code follows the vendor kernel; the
first runs of `cpu_test` answer what it cannot tell (see [Open questions](#open-questions)).

## Build

```sh
cargo build --release
make bin APP=cpu_test         # target/armv7a-none-eabihf/release/cpu_test.bin
make img APP=uart_boot        # uart_boot.img, an Android boot image
make tar APP=uart_boot        # uart_boot.tar.md5, for Odin's AP slot
```

On Windows, `make.ps1` has the same targets: `.\make.ps1 img -App uart_boot`,
`.\make.ps1 send -App cpu_test -Port COM5 -Monitor`. `Get-Help .\make.ps1 -Detailed` lists them.

The target (`armv7a-none-eabihf`, tuned for the Cortex-A15; the A7 runs the same code) is set in
`.cargo/config.toml`, the toolchain in `rust-toolchain.toml`.

## The console: UART2 through a jig

The debug UART (UART2, 115200 8N1, `console=ttySAC2`) comes out on the micro-USB port when the
phone's USB switch sees a UART jig: **619 kΩ between ID (pin 4) and ground**, D− = TX of the
phone, D+ = RX. Connect a USB serial adapter at the phone's logic level to D+/D−/GND.
SBOOT prints its own log there too.

## Installing uart_boot (once)

Keep the stock image (`galaxy_s4/BOOT.img`, taken from the eMMC) to go back to Android.

1. `make img APP=uart_boot` (or `make tar APP=uart_boot` for Odin).
2. Download mode: power off, then hold **volume down + home + power**, then volume up.
3. Either Heimdall: `heimdall flash --BOOT target/armv7a-none-eabihf/release/uart_boot.img`
   (`make flash APP=uart_boot`), or Odin: `uart_boot.tar.md5` in the AP (PDA) slot.
4. The phone restarts into `uart_boot`, which prints its banner on the UART.

Back to Android: `heimdall flash --BOOT galaxy_s4/BOOT.img` in download mode. Download mode
belongs to SBOOT, so it is there whatever the BOOT partition holds.

## Each build: run it from RAM

```sh
make send APP=cpu_test PORT=/dev/ttyUSB0 MONITOR=1
.\make.ps1 send -App cpu_test -Port COM5 -Monitor     # Windows
```

`tools/uartboot.py` sends `<app>.bin`; `uart_boot` puts it at `0x50000000`, checks its length,
CRC-32 and zImage magic, and jumps there with the MMU and caches off and SBOOT's `r0`-`r2`. The
application's startup moves it down to its link address, `0x40008000`. The protocol is described
in `uart_boot/src/main.rs`. At 115200 baud an image takes about 1 s per 11 KB.

To load again, restart the phone: the applications' `r` key, or hold power + volume down. With
`--wait 30` the script waits for `uart_boot`'s banner, so it can be started first.

Keys in `uart_boot`: `r` restart, `d` restart into download mode, `p` power off, `i` print the
boot state again.

## How an image starts

- The image begins with a zImage header (`startup.s`), the format SBOOT boots. The boot image
  header's addresses (base `0x10000000`, as the stock image) are not used by SBOOT.
- `_start` keeps `r0`-`r2`, leaves HYP mode if it was entered there (by `ERET`), masks
  interrupts, lets only core 0 of the cluster continue, turns the MMU and caches off, and copies
  the image to its link address if it was started elsewhere: downwards (from `uart_boot`'s stage,
  or anything above) or upwards (from at least 4 KiB below).
- Then VBAR, a stack per mode, `.bss`, VFP/NEON, and `main` in Non-secure SVC with the MMU off.

`memory.x` keeps applications at `0x40008000`-`0x40408000`: the ATAGS are at `0x40000100`, the
stock command line reserves `0x46000000` (`sec_log`), and SBOOT's framebuffer, still on the
panel, is at `0x67000000`.

## Open questions

What the vendor kernel does not say, and `cpu_test` (or `uart_boot`'s banner) prints:

- where SBOOT puts the kernel (`started at`), and in which mode (`entry CPSR`);
- which cluster it starts (A15 or A7), and the chip revision, which decides how the PMU numbers
  the cores (`pmu::core_index`);
- whether the secure firmware lets the Non-secure world set `ACTLR.SMP` (`NSACR`), which
  `mmu::enable` and `smp` need;
- the DRAM ranges in the ATAGS: the MMU maps all 2 GiB as Normal memory, which should be
  narrowed if the secure world keeps part of it;
- whether the MCT and the generic timer run (`MCT:`, `CNTFRQ`).
