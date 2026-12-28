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
  - `mmu`: identity map, caches on (L1 + the cluster's L2), maintenance by address and by set/way;
    the kernel's sections privileged only, `0x2000_0000..0x4000_0000` left for user mode
  - `user` (feature `user`): user mode and address spaces, as the tablet's HAL has them: `enter`
    runs a `Context` unprivileged until an `svc`, an interrupt or a fault takes the core back;
    `AddressSpace`, a process's table (4 KiB pages, an ASID, W^X; its tables PXN and in a domain
    the kernel keeps closed)
  - `pstore`: a few lines kept in the last MiB of DRAM across a restart, for a test with no
    console to leave its report to the next program (ferrite-ui-xxl's firmware logs it)
  - `smp`: starting cores 1-3 of the boot cluster through the secure firmware's pen
  - `kfc`: the Cortex-A7 cluster: its power and clock state, and starting its cores 1-3 beside
    the A15s (MMU and data cache off, the clusters not being coherent), with uncached mailboxes
  - `switcher`: moving the running core 0 to the other cluster and back, as the kernel's
    big.LITTLE switcher does: the firmware's save and shutdown calls, the context handed over,
    the old core powered off; on the A7s with MMU and caches on
  - `kfcfreq`: the A7 cluster's clock (KPLL) from 200 MHz up, and with voltage scaling its
    `vdd_kfc` (BUCK6) from the kernel's A7 table for this chip's group, up to the kernel's
    1200 MHz
  - `smc`: calls into the secure monitor
  - `atags`: the bootloader's ATAGS (DRAM ranges, command line)
  - `irq`: interrupt handlers per GIC ID, dispatched from the IRQ exception; `wfi` idling
  - `input`: the touch screen, touch keys, keys and console as one queue of timestamped
    events (touch down / move / up per slot, button down / up, console bytes), from
    interrupts
  - `drivers::{combiner, eint}`: the interrupt combiner, and GPIO pins as interrupts (GPX
    wake-up interrupts, grouped interrupts of the other banks)
  - `chipid`, `drivers::{uart, mct, gic, gpio, pmu}` (PMU: restart, restart into download mode, power off)
  - `drivers::{fimd, dsim, s6e8fa0}`: the display controller (state, bring-up with a buffer
    of its own, drawing into the window it scans out), the DSI master (bring-up in video mode, DCS writes) and the S6E8FA0 panel
    (reset, power-on and power-off commands, 54 brightness levels computed from its
    calibration as the vendor kernel does)
  - `drivers::display`: the whole display from reset in one call, with a brightness level,
    and with its PMIC supplies off and on
  - `drivers::{hsi2c, s2mps11}`: the HS-I2C master (polled) and the S2MPS11 PMIC on HS-I2C1
  - `drivers::rtc`, `time`: the S2MPS11's real-time clock (the vendor kernel's `rtc0`), read
    and set, its alarm 0 (the PMIC's interrupt line, EINT7), and calendar dates to and from
    seconds since 1970
  - `standby`: light standby on the power key: the display, the touch screen and touch keys
    (`Input::suspend`/`resume`) off with their supplies, WiFi held in reset, cores 1-3 parked
    by a software interrupt, the A15s at 200 MHz, core 0 in `wfi` with only the power key's
    interrupt enabled, or the chip in LPA (`Options::lpa`: cores 1-3 and the power domains
    off, DRAM in self-refresh); short and long presses told apart
  - `suspend` (experimental: the phone sleeps and does not wake): the chip's sleep mode as the
    vendor kernel enters it, through the secure monitor's `SMC_CMD_SLEEP`, the state of the
    blocks that lose power saved and put back, and the resume entry in `startup.s`
  - `wifi`: WiFi from nothing to a joined network in one call: the chip's firmware started at
    the fastest SDIO clock that loads it, a scan, a WPA2-PSK join (`uart_boot` and
    `standby_test` use it)
  - `drivers::{spi, wm5102}`: the SPI master (polled, the chip select a GPIO, its clock from the
    crystal) and the WM5102 audio codec on SPI2: power-up through `LDOENA` and `/RESET`, its ID,
    revision and boot, the vendor kernel's patches, FLL1 from the crystal on `CLKOUT` to SYSCLK,
    AIF1 as I2S clock master, AIF1's channels to the speaker (SPKOUTL) or the headphones
    (HPOUT1), their volume and mute
  - `drivers::es325`: the Audience ES325 voice processor on HS-I2C0, which sits in the I2S data
    lines between I2S0 and the codec: its 1.1 V supply (LDO23), reset, firmware load (Android's
    `es325_fw.bin`, not in the repository) and the passthrough that lets the data through
  - `drivers::{audss, i2s}`: the audio subsystem's power domain and clocks (I2S0 and its pins,
    GPZ); I2S0 as clock slave sending 16-bit stereo from its FIFO, polled, or from a ring in
    the audio subsystem's RAM by its own DMA (IDMA), and receiving
  - `drivers::wdt`: the watchdog, a safety net that restarts the phone when a test hangs
  - `heap` (feature `heap`): the global allocator, TLSF (`rlsf`) over the region `link.x`
    reserves after the stacks (`__heap_size` in `memory.x`), behind a lock all cores share
  - `embassy` (feature `embassy`): async tasks with Embassy, an executor per core, the
    `embassy-time` driver on the MCT's comparator 0 (1 µs ticks), a `critical-section` for all
    cores
  - `drivers::tmu`, `asv`, `cpufreq`, `thermal`: the four temperature sensors in °C, this
    chip's voltage group from its fuses, the A15 cluster's clock set from 200 MHz up to the
    rate SBOOT left, with the kernel's voltage for each rate if asked (never above SBOOT's),
    and a governor that lowers the clock at temperature trips and raises it again as the chip
    cools
  - `drivers::{i2c, synaptics}`: the I2C master (polled) and the Synaptics RMI4 touch screen on
    I2C0 (supplies, PDT scan, F01, F12 finger slots)
  - `drivers::{i2c_gpio, touchkey}`: a bit-banged I2C master and the Cypress touch keys (menu,
    back) with their LEDs
  - `drivers::{pwm, max77803, vibrator}`: the PWM timers, the MAX77803 (charger, MUIC, haptic)
    on its bit-banged bus, and the vibration motor (haptic driver, PWM timer 0, LDO14)
  - `drivers::gps`: the GPS, a Broadcom BCM47521 on UART1 (GPA0(4-7), flow control, 921600
    baud from the crystal as `gps.xml` has it), its power pin `GPS_PWR_EN` (GPX1(0)) and
    `GPS_HOST_WAKE` (GPX0(6), EINT6); `gps::bri`: the boot ROM (autobaud, flow control,
    version, the ROM patch checked block by block, out of the ROM); `gps::frame`: the packets
    after it (framing, escapes, CRC-8); `gps::link`: RPCs in packets, reliable packets acked
    and resent; `gps::search`: satellite searches (GPS PRNs, GLONASS channels), their events,
    the chip's asserts; the protocol as far as known: [docs/gps.md](docs/gps.md);
    `drivers::uart` sets up a UART of its own (clock, 8N1, baud, flow control, loopback)
  - `drivers::max17048`: the fuel gauge on its bit-banged bus (voltage, state of charge)
  - `drivers::mmc`, `gpt`, `crc32`: the eMMC through DW MMC channel 0 as SBOOT leaves it (reads
    polled or by the IDMAC; writes only through a `PartitionWriter`, USERDATA alone), the GUID
    partition table, zlib's CRC-32
  - `drivers::{dw_mmc, sdio, bcm4335}`: DW MMC channel 1 set up from reset as an SDIO host
    (polled), the SDIO card protocol, and the BCM4335 WiFi chip's power, card start, backplane,
    ID and cores, 1 or 4 bits up to 12 MHz; its firmware loaded and started, its console read
- `exynos_5410_usse/`: the USSE assembler (the SGX544's shader instructions, text to words
  and back), `no_std`; every encoding checked against the stock driver's own assembler
  ([docs/usse.md](docs/usse.md))
- `exynos_5410_usc/`: the shader compiler, `no_std`: a program built in Rust value by value
  or written as text (floats, integers, textures, selects, `if` blocks), compiled to USSE instructions, registers allocated; its
  operands fitted by trying them on the assembler's encoder
- `hello_world/`: console echo
- `cpu_test/`: reports what SBOOT left (entry mode, load address, cluster, NSACR, caches, timers,
  ATAGS, PMU core states, keys), then turns the MMU on and measures memory
- `smp_test/`: starts cores 1-3 and checks an atomic counter shared by all four
- `display_test/`: reports the display state, measures the refresh rate, draws colour bars and
  a moving square into the bootloader's framebuffer
- `panel_test/`: brings the DSI link and the panel up again with this crate's code
- `fimd_test/`: sets FIMD up again with this crate's code and a buffer of its own, then the
  whole display path (DSI master, panel, FIMD) from reset; steps the panel's brightness
- `touch_test/`: powers the touch screen, lists its RMI4 functions and draws the fingers on
  the display; reports the touch keys
- `irq_test/`: the timer, console, keys, touch screen and touch keys as interrupts, idling in
  `wfi` between them
- `input_test/`: finger painting on `input`: keys set the brightness, clear the screen, turn
  the display off and on, change the brush; a finger or key going down buzzes the motor
- `vibe_test/`: sets the vibration motor up and buzzes it from the console: short, long, a
  pattern, the strength in steps
- `gps_test/`: UART1 tested on itself (loopback) at each baud rate, the GPS powered and
  started as `gpsd` does (boot ROM, version, ROM patch from `firmware/gps/`, written by
  `tools/gps_patch.py` from the stock `gpsd`), the packets after it decoded; `gpsd`'s start-up
  replayed (`tools/gps_startup.py`) and a cold search of every satellite run by our own code;
  a bridge for the stock `gpsd` under qemu (key `B`); listened to: what it sends in hex and ASCII, receive errors, CTS, `HOST_WAKE`; keys power,
  restart, baud, flow control
- `battery_test/`: reads the fuel gauge and the charger every 5 s, writing nothing
- `thermal_test/`: the temperature sensors, the A15 clock and voltage as SBOOT left them, the
  ASV fuses, a sweep of every allowed rate measured by the cycle counter at SBOOT's voltage and
  with voltage scaling, the temperature under load with scaling off and on, and the governor
  with trips just above the temperature it starts at
- `async_test/`: the heap (`Vec`, `Box`, `String`, `BTreeMap`, the cost of a small allocation,
  a request too large refused), then Embassy: timers on core 0, tasks on cores 1-3 with
  channels between them, a job that allocates run on the three at once
- `standby_test/`: reads the RTC (and sets it from the console's `set YYYY-MM-DD HH:MM:SS`),
  shows our own buffer at 10% brightness, runs the touch screen and keys and a worker on each
  of cores 1-3, and goes into standby on a short press of the power key, reporting how long,
  how much of it asleep, how long each worker stood still, and the RTC against the MCT;
  `wifi` joins the network first (the firmware built in from `firmware/wifi/`), takes a lease
  and answers pings, then joins again after each standby
- `suspend_test/`: suspend to RAM (`suspend`): the display and WiFi off, the local power
  domains off, the PMIC's alarm checked awake, then a sleep to be woken by the SoC RTC's tick
  (10 s), the PMIC's alarm (20 s) or the power key; what each block looked like on waking.
  Its report goes to the `pstore` and to USERDATA's `xxl/pstore.txt` (a restart by the keys
  loses DRAM; ferrite-ui-xxl's `GET /api/pstore`). Constants: `RESTART` (the bootloader boots
  on waking instead of resuming: the wake-up alone), `DUMP_ONLY` (the non-secure SYSRAM page
  printed, no sleep). It does not wake (README)
- `audio_test/`: the WM5102 codec's bus (SPI2), clock and pins as SBOOT left them, then the
  codec from reset to AIF1 clocking out 48 kHz I2S, and I2S0's pins sampled to count BCLK's and
  LRCLK's edges; then the ES325 booted into passthrough (its firmware built in from
  `firmware/audio/`), the speaker path, and 1 kHz tones through I2S0, from the CPU and by DMA;
  keys to play them again on either output or one channel, change the volume and mute while
  one plays, loop AIF1 back to I2S0's receiver, turn MCLK1 off and on, read and write registers
- `user_test/`: user mode on core 0: two processes' registers (r0-r12, SP, LR, d0-d31, FPSCR)
  kept across calls, timer interrupts and the kernel's VFP use; an endless loop preempted;
  faults (the kernel's memory, the SoC's, null, holes, code written, data run, a privileged
  instruction); two ASIDs, live pages unmapped and made not executable; the kernel's own touch
  of the window a domain fault, its run of a user page with the domain open a permission fault
  (PXN); a call's cost. Leaves its report in the `pstore` and restarts the phone
- `kfc_test/`: the Cortex-A7 cluster as SBOOT left it (power, KPLL, `vdd_kfc`, the SYSRAM boot
  words), then its cores started from the keyboard, each reporting its ID registers,
  cache sizes and its clock every 10 ms; `a` starts cores 1-3, turns voltage scaling on and
  sweeps every A7 rate up and down, each confirmed by the running cores' cycle counters; `e`
  measures the A7s' cost at each rate by the battery's voltage sag and the temperature sensors
- `ext4_test/`: ext4 on USERDATA (`exynos_5410_ext4`, over the user's `ext4_rs`): what it holds, the
  first-run format after the `F` key, mount, a counter and an 8 MiB file written and read back
- `emmc_test/`: reads the eMMC: status, `EXT_CSD`, the GPT, a checksum of each partition's start
- `wifi_test/`: powers the WiFi chip, starts its SDIO card, loads and starts its firmware (built
  in from the ignored `firmware/wifi/`) and prints the firmware's console; key `a` the bus tests
- `gpu_test/`: wakes the PowerVR SGX544MP3 (phase G0): `vdd_g3d`, the power domain, VPLL and
  the GPU's clocks, init script part 1, the MP reset, the master's and each core's ID registers
- `gpu_uk_test/`: loads the GPU's stock microkernel (from the ignored `firmware/sgx/`,
  `tools/sgx_blobs.py`) and starts it (phase G2), then reports what it did
- `gpu_render_test/`: the GPU's first render (phase G2): a TA kick and the 3D pass after it,
  which copies a pattern the CPU draws into the bootloader's framebuffer through the texture
  unit and the pixel back end; compares every pixel. Then the first triangle over it, drawn
  through the TA's primitive path
- `gpu_cube/`: an application on the GPU API (`drivers::gpu`, G3): a turning lit, textured
  cube over a gradient, shown at the vertical sync, triple buffered
- `g2d_test/`: FIMG2D, the 2D engine (`drivers::g2d`): fills, copies, rotations, scaling,
  blending and format conversion, each checked pixel by pixel against a model and timed; then
  a picture on the screen drawn by the engine
- `pmic_test/`: reads the S2MPS11 over HS-I2C1, writing nothing to it: ID, power-on source,
  every LDO's mode and voltage
- `uart_boot/`: stays in the BOOT partition and runs every new image from RAM, sent over the UART
  or, with WiFi built in, over HTTP
- `tools/`: `uartboot.py` and `httpboot.py` (senders), `mkbootimg.py` (boot image laid out as the
  stock one),
  `odintar.py` (Odin `.tar.md5`), `sgx_blobs.py` (the GPU's microkernel and PDS programs out of
  the stock `libsrv_init.so` and `libsrv_um.so`, into the ignored `firmware/sgx/`),
  `dwarf_structs.py` (structure layouts from the stock blobs' DWARF), `blob_emu.py` (a stock
  blob's functions run under Unicorn), `libusc.py` (the stock USSE assembler as an oracle),
  `usse_probe.py` (where an instruction's fields go), `usse/` (host tool: `asm`, and `diff`,
  the differential tester)

**Next steps:** [docs/PLAN.md](docs/PLAN.md).

**Status:** `uart_boot` runs on the phone from the BOOT partition. The rest follows the vendor
kernel and is checked by `cpu_test` and `smp_test` (see [Measured](#measured) and
[Open questions](#open-questions)).

## Build

```sh
cargo build --release -p cpu_test
make bin APP=cpu_test         # target/armv7a-none-eabihf/release/cpu_test.bin
make img APP=uart_boot        # uart_boot.img, an Android boot image
make tar APP=uart_boot        # uart_boot.tar.md5, for Odin's AP slot
```

On Windows, `make.ps1` has the same targets: `.\make.ps1 img -App uart_boot`,
`.\make.ps1 send -App cpu_test -Port COM5 -Monitor`. `Get-Help .\make.ps1 -Detailed` lists them.

Build one application at a time (`-p`, as the scripts do): a build of the whole workspace unites
the features each asks of `exynos_5410_rs`, and `heap` or `user` (async_test's, user_test's)
then link `alloc` into applications that have no allocator, which fail to link.

The target (`armv7a-none-eabihf`, tuned for the Cortex-A15; the A7 runs the same code) is set in
`.cargo/config.toml`, the toolchain in `rust-toolchain.toml`.

## The console: UART2

The debug UART (UART2, 115200 8N1, `console=ttySAC2`) can be reached two ways. SBOOT prints its
own log there too.

**Through a jig on the micro-USB port**: the phone's USB switch routes the UART to the port when
it sees **619 kΩ between ID (pin 4) and ground**; D− = TX of the phone, D+ = RX. Connect a USB
serial adapter at the phone's logic level to D+/D−/GND.

**On the AP/CP JTAG connector**, on the main board to the right of the rear camera: wires
soldered to its pads, no resistor or jig needed (how this repository's measurements were
taken).

![AP/CP JTAG connector](docs/images/jtag-port.jpeg)

| Pin | Signal |
|---|---|
| 11 | `AP_TXD`, the phone's TX: to the adapter's RX |
| 17 | `AP_RXD`, the phone's RX: to the adapter's TX |
| 19, 20 | ground |
| 1 | `VCC_1.8V_AP`: the I/O level is 1.8 V, so the adapter must work at 1.8 V |

The other pins are the application processor's (`AP_JTAG_*`, odd) and the modem's (`*_CP`,
even) JTAG.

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
`--wait 30` the script waits for `uart_boot`'s banner, so it can be started first. With
`--monitor` (`-Monitor`, `MONITOR=1`) it then prints what the phone says and sends it each key
typed, so the applications' keys work from the same window; Ctrl-C or Ctrl-] quits.

Keys in `uart_boot`: `r` restart, `d` restart into download mode, `p` power off, `i` print the
boot state again, `s` stay (no autoboot this power-on), `b` boot `init` now.

### Booted at power-on: `init`

`uart_boot` boots `init` from USERDATA (our ext4) by itself, looking for it as Linux looks for
its first program: the path an `init=` on SBOOT's command line names, then `/sbin/init`,
`/etc/init`, `/bin/init`, `/bin/sh`. The first that can be started is; one that is missing, or
is neither of the two below, is passed over (and said on the UART).

- An **image**, a `make bin` output as it is sent to `/boot`: read to `0x50000000` and started,
  with SBOOT's `r0`-`r2`.
- A **script**, a file starting with `#!`: its first line names its interpreter, an image on
  USERDATA by its path, and at most one argument, all that follows the path. The interpreter
  is started in the script's place (one level: an interpreter is an image), and handed the
  script in its ATAGS, written over SBOOT's at the same address: the command line is SBOOT's,
  then the first line's argument, then `script=<path>`; `ATAG_INITRD2` gives the script's
  bytes in DRAM (all of them, right after the list, below `0x40008000`) and their count. A
  script is at most 16 KiB.

```sh
python3 tools/httpboot.py --host 192.168.88.160 --put target/armv7a-none-eabihf/release/cpu_test.bin=/sbin/init
```

```text
#!/boot/kernel.bin console=uart2 quiet
whatever the interpreter reads from here on
```

`uart_boot` starts it 5 s after WiFi has its address, or 3 s after the first 2 s without
WiFi, unless something asked for the loader first: volume down held at power-on, the key `s`,
an image over the UART, or any `POST`, `PUT` or `DELETE` over HTTP. So sending an image as
usual, with `--wait` from before the restart, still runs it instead. `init` is a file like any
other on USERDATA: `--put`, `--tree` and `--delete` write and remove it, and an application may
write it itself. Without one that can be started, `uart_boot` keeps waiting.

Run on the phone (2026-12-22, the loader itself sent to `/boot`): with `/sbin/init` a script
naming a program that is no image, it is passed over and `cpu_test.bin` as `/bin/init` is
read in 17 ms and started; with `/etc/init` holding `#!/boot/cpu_test.bin hello=world second`
(81 bytes), `cpu_test` starts and lists SBOOT's tags, the command line ending in
`hello=world second script=/etc/init`, and `Initrd` at 0x40000438, 81 bytes. With nothing
that can be started the loader says so and waits. WiFi came up from
`/usr/lib/firmware/wifi/` and `/etc/wifi.txt`, and `POST /system/wifi.txt` saved `/etc/wifi.txt`.

### Charging while off

A charger plugged into a phone that is off makes SBOOT start `uart_boot` too, with
`androidboot.mode=charger` on the command line (measured; its `console=ram` too). `uart_boot` then shows the charging
screen (`uart_boot/src/charge.rs`), as the stock firmware does: a battery filling green and
the charge in percent, the screen off after 8 s (the UART's keys still work), back on at a short press of the
power key.
Holding the key 2 s turns the phone on (WiFi, then `init`); pulling the cable
out powers it off. `GET /info` shows SBOOT's command line and the PMIC's power-on cause. A
build with `UART_BOOT_CHARGE=1` shows the screen at every power-on, to try it from RAM
(`cargo build --release -p uart_boot`, then `httpboot.py`).

### Over WiFi

With the WiFi chip's firmware and a network in `firmware/wifi/` (`bcmdhd_sta.bin`,
`nvram_net.txt` from the stock system, and `network.txt`: the network's name and passphrase on
two lines; none of them committed), `uart_boot` is built with WiFi. 2 s after power-on (the UART
alone meanwhile) it joins the network with WPA2, gets an address by DHCP and prints it, then
takes images over HTTP and the UART together:

```sh
make send APP=cpu_test HOST=192.168.88.160 PORT=/dev/ttyUSB0 MONITOR=1
.\make.ps1 send -App cpu_test -Http 192.168.88.160 -Port COM5 -Monitor     # Windows
curl --data-binary @target/armv7a-none-eabihf/release/cpu_test.bin http://192.168.88.160/boot
```

The three files can live on USERDATA instead, once it is our ext4 (`ext4_test` formats it):
`uart_boot` reads `/usr/lib/firmware/wifi/wififw.bin`, `/usr/lib/firmware/wifi/wifinv.txt` and
`/etc/wifi.txt` first, each falling back to the build's copy, and `POST /system/<NAME>` saves
one of the three where it belongs (the directories made):

```sh
python3 tools/httpboot.py --host 192.168.88.160 --system firmware/wifi/bcmdhd_sta.bin     --system firmware/wifi/nvram_net.txt --system firmware/wifi/network.txt
```

(`wifi.txt` takes the two lines of `network.txt`, or `ssid=` and `password=` lines.) Then a
`uart_boot` built without `firmware/wifi/`, or with `UART_BOOT_BUILT_IN=0`, still joins the
network.

`tools/httpboot.py` sends `POST /boot` with the image's CRC-32 in `X-CRC32`, which `uart_boot`
checks before it answers and starts the image; `-Monitor` then opens the UART monitor alone. The
name `exynos5410` goes with the DHCP request, which many routers resolve. `$EXYNOS_HOST` sets
the default host. Before the jump `uart_boot` powers the chip off and turns the MMU and caches
off, so the application starts as it does from the UART.

### Files on USERDATA

A system that an application starts from USERDATA (a `/bin`, `/sbin`, `/usr/lib`, ...) is
written by `uart_boot` too, once USERDATA is our ext4. A whole tree at once, as a tar archive:

```sh
python3 tools/httpboot.py --host 192.168.88.160 --tree root/          # root/bin/x becomes /bin/x
python3 tools/httpboot.py --host 192.168.88.160 --tree root.tar.gz --at /usr
curl --data-binary @root.tar.gz http://192.168.88.160/tree            # or /tree/usr
```

`POST /tree` (or `/tree/<PATH>`) takes a tar archive, packed with gzip or not, of at most
64 MiB as sent and 256 MiB opened. Its directories are made, its files written over the ones
there; what the archive does not name stays, so a second archive adds to the first. Links and
devices are left out and counted in the answer (our ext4 has neither), as are owners, modes
and times. Names may be ustar's, pax's or GNU's long ones; one with `..` in it refuses the
archive from that entry on. `--tree DIR` packs the directory itself, so no `tar` is needed.

Single files and directories, by path:

```sh
python3 tools/httpboot.py --put hello=/bin/hello --mkdir /tmp --delete /bin/old --ls /bin
curl -T hello http://192.168.88.160/fs/bin/hello        # PUT: write a file, directories made
curl -X PUT http://192.168.88.160/fs/tmp/               # a / at the end: make a directory
curl -X DELETE http://192.168.88.160/fs/bin/old         # a file, or an empty directory
curl http://192.168.88.160/fs/bin                       # list: directories with /, files with sizes
```

The file system itself is made anew by `POST /format`, which ERASES all of USERDATA: every
file, `init`, and the WiFi files (so a `uart_boot` built without `firmware/wifi/`
has no WiFi after it until the three files are sent again, which then takes the UART). It asks
for the body `erase USERDATA`, and refuses a partition that is not where this phone has it;
whether a file system of ours or anyone else's was there, it is formatted. `httpboot.py
--format` asks before sending, unless `--yes`, and does it before everything else:

```sh
python3 tools/httpboot.py --format --system firmware/wifi/bcmdhd_sta.bin     --system firmware/wifi/nvram_net.txt --system firmware/wifi/network.txt --tree root/
curl --data "erase USERDATA" http://192.168.88.160/format
```

A file is written in place after the one there is removed, so a power loss in the middle can
leave it short, and a tree half unpacked: send it again. Like every `POST`, these keep
`uart_boot` from booting `init`, so several can follow each other, and an
image after them (`httpboot.py --tree root/ nuve.bin` does both, the tree first). The archive
reading and the writing are in `uart_boot/src/archive.rs` and `tree.rs`, which know nothing of
the card: tried on a host against an ext4 in memory, checked with `e2fsck`. On the
phone (2026-12-22): a tree of 3 files and 7 directories (20 KiB packed, 80 KiB opened)
unpacked in 32 ms, a 32 KiB file put in 20 ms, directories made, listed and removed, a
directory with files and a path with `..` refused; a system started from what was written.
`POST /format` there: refused with another body, nothing erased; with the words, USERDATA (ours
before) formatted in 3339 ms, 17574 blocks written, `system/` and a tree sent after it in the
same run, the file system then mounted by an application, and by `uart_boot` after a restart,
which joined the network with the files sent.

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

## Measured

`uart_boot`'s banner on a GT-I9500 (bootloader I9500XXUHOH6):

```
uart_boot: Exynos 5410 rev 0x23, cluster 0 core 0 CortexA15, entered in Supervisor mode at 0x40008000
uart_boot: r0 0x0 r1 0x270f r2 0x40000100
uart_boot: DRAM 0x40000000..0x60000000
uart_boot: DRAM 0x60000000..0x80000000
uart_boot: DRAM 0x80000000..0xa0000000
uart_boot: DRAM 0xa0000000..0xbfd00000
```

- SBOOT puts the kernel at exactly 0x40008000 and starts it in SVC mode; a boot image without
  a ramdisk is accepted.
- The chip is revision 2.3; the boot cluster, MPIDR cluster 0, is the Cortex-A15 one, so its
  cores are PMU cores 0-3.
- The top 3 MiB of DRAM, 0xBFD00000-0xC0000000, are not in the ATAGS: the MMU leaves them unmapped.

`smp_test`:

```
=== smp_test: cluster 0, CortexA15 ===
MMU on, ACTLR 0x00000040
core 1: PMU #1 status 0x90000 before
core 1 online: CortexA15, MPIDR 0x80000001, SCTLR 0x00c5187f
core 1 started in 269 us
...
4 cores, counter 4000000 of 4000000: OK
```

- The Non-secure world may set `ACTLR.SMP`, so `mmu::enable` and coherency work.
- Cores 1-3 are powered off when the image starts (PMU status 0x90000). The vendor kernel's
  sequence starts each in about 260 µs: PMU power, the entry address at SYSRAM_NS + 0x1C,
  `sev`; no SMC, and no `SWRESET` on cluster 0. The four A15s then share memory coherently.

`cpu_test`:

- Cortex-A15 r2p3; L1 32 KiB I + 32 KiB D, L2 2 MiB 16-way, 64-byte lines everywhere.
- The MCT counts at 24 MHz. The generic timer counts at the same rate, but `CNTFRQ` is 0: the
  firmware never sets it, so code must not rely on it.
- SBOOT leaves the CPU at about 800 MHz. With the MMU and caches on, writes are 71 times faster
  and reads 38 times.
- `NSACR` 0x00060c00: CP10/11 and `ACTLR.SMP` are the Non-secure world's.
- The command line gives `lcdtype=4227143` (0x408047): panel ID 7, the S6E8FA0 "I" panel of the
  vendor kernel (`s6e8fa0_I_mipi_lcd.c`).

`display_test`: the bars and the moving square show on the panel.

- SBOOT leaves the display running in video mode, 1080x1920 at 59.94 Hz (pixel clock about
  133 MHz, the vendor kernel's 134 MHz `sclk_fimd`), timing as in the board file: h bp 16 fp 40
  sw 10, v bp 3 fp 12 sw 1.
- The path is FIMD1 -> mDNIe -> DSIM1 (`DISP1BLK_CFG` 0x00804001).
- One window, win2: 32-bit A888 (`WINCON2` 0x00008035), the full screen, buffer at 0x67000000,
  stride 4320 bytes (no padding).
- Pixels are `0x00RRGGBB`: the bars show in the expected order (white, yellow, cyan, green,
  magenta, red, blue, black).
- Drawing the full screen with the caches on and cleaning it takes 5 ms; a 200-pixel square
  moved one step per frame for 212 frames without missing one.

`panel_test`:

- Our own DSI bring-up (`Dsim::init`) gives the picture back with the panel left as SBOOT set
  it; its registers equal SBOOT's except the horizontal front porch (kernel 32, SBOOT 40).
- The panel answers reads: ID `40 80 47` (= `lcdtype` 0x408047). SBOOT leaves the kernel's
  reference gamma in it (V255 0x100, the rest 0x80), AOR `09 00 00 00 00 03 f4`, ELVSS `0a 00`.
- The panel must leave reset with the clock lane in LP-11. Reset with the continuous HS clock
  running, it reads back fine until sleep out, then answers every read with SoT / SoT sync
  errors and stays dark. With the HS clock off during the reset, sleep out and display on alone
  light it again (power mode 0x08 -> 0x1c, 0x9c once FIMD runs); commands may stay in HS.
  The software reset does not clear `CLKCTRL`, so `Dsim::init` drops the HS clock request
  before the panel reset.
- With that, the panel and the DSI link both come up from reset with this crate's code
  (key 3: `Dsim::init` in 36 ms, power mode 0x1c, 0x9c with FIMD running, 60 frames per
  second), with or without the brightness registers (keys 3, 5). FIMD, mDNIe and the supplies
  are still SBOOT's.

`fimd_test`:

- `fimd::init` sets FIMD1 up with a buffer of its own (0x68000000) and gets the same registers
  as SBOOT, `VIDCON1`'s status bits aside: `sclk_fimd` and `sclk_mdnie` 133 MHz from
  `mout_mpll_bpll` (`CLKSRC_DISP1_0` 0x66, `CLKDIV_DISP1_0` 0x33), `VIDCON0` 0x00010023,
  timing as the board file, win2 24-bit (`WINCON2` 0x802f).
- It works through mDNIe and IELCD as SBOOT left them (`DISP1BLK_CFG` 0x00804001), and with
  mDNIe bypassed (0x00808000, `DP_MIE_CLKCON` 0): 60 frames per second either way, colours
  alike. With the DSI master and the panel from reset as well (`display::init`), nothing of
  SBOOT's display setup is used; the PMIC supplies are still SBOOT's.
- Brightness: the 54 levels computed from the panel's MTP dim it from 300 down to 10 nit and
  back. The ELVSS base, the second parameter of `0xB6` read as the kernel does (3-byte DCS
  read; `28 0a 00`), is 0x0A after SBOOT, so ELVSS goes from 0x0A (300 nit) to 0x19 (105 nit and below).

- Supplies: `display::power_off` and `power_on` (keys `o`, `p`, `c`) switch LDO25 and LDO28
  off and on again through the PMIC, and the display comes back each time (power mode 0x9c, 60
  frames per second). SBOOT leaves LDO25 at 0xd4 (on), LDO28 at 0xec (on, 3.0 V); off they
  read 0x14 and 0x2c, and the panel stops answering reads (timeout). Back on in the kernel's
  modes, LDO25 0x54 (on with `PWREN`), LDO28 0xec; `power_on` takes 0.28 s.

`touch_test`:

- SBOOT leaves the touch screen off: LDO32 0x14 and LDO17 0x32 (off), I2C0 at its reset values,
  GPB3(0-1) and GPX1(6) inputs. `Touch::power_on` turns LDO32 on (0xd4, 1.8 V) and LDO17 on with
  `PWREN` (0x72, 3.3 V); I2C0 runs at 378 kHz (`aclk_66` / 16 / 11).
- The controller answers at 0x20 after the 150 ms wait. PDT: F34 (flash), F01, F12, F54
  (page 1), F55 (page 3), F51 (page 4), one interrupt source each, bits 0-5. Product ID
  `SY 01`, F01 device status 0x81 (unconfigured: reset since the last configuration),
  interrupt status 0x02.
- F12: 10 finger slots at data 0x0006, max 1079 x 1919 (the screen's pixels, no scaling or
  flip needed), 28 rx and 16 tx electrodes, as the board file says. Touches are reported where
  they are pressed, all over the screen (contact width about 6 x 6). The attention line goes
  low with new data and high again when the interrupt status is read.
- Touch keys: SBOOT leaves LDO30 and LDO38 off (0x14, 0x28) and the bus pins inputs. Powered
  (LDO30 0xd4, LDO38 0xe8 at 2.8 V), the Cypress controller answers at 0x20 on the
  bit-banged bus: firmware 0x12, module 0x09. Dual detection takes on the second try each
  time from power-on (the first flag read is not 1), so the retries matter. Events: menu 0x01
  down, 0x02 up; back 0x04 down, 0x08 up; the interrupt line falls with each. The LED command
  turns the key lights on and off; power off and on (`k`) works again after the fix.
- The phone gets warm running this (the battery, on a cable, stays cool): one core polls at
  about 800 MHz without `wfi`, and SBOOT's clocks stay on.

`user_test` (2026-12-03, the A15 r2p3 at SBOOT's 800 MHz, sent over WiFi, its report read
from the firmware's log after the restart):

- Every check passes: 2000 + 2000 calls of two processes with 155 interrupts in between and no
  register changed, the faults' kinds, addresses and status as on the tablet, 1000 rounds of
  two ASIDs with no mix-up.
- `ID_MMFR0` 0x10201105: VMSA support 5, PXN implemented. A user page run by the kernel with
  the user window's domain open (as in user mode) gives a permission fault (IFSR 0x0F): the
  PXN of the page table's first-level descriptor.
- A call to the kernel and back: 1177 ns (942 cycles), the tablet's A9 452 ns at 1000 MHz:
  both save and load all of d0-d31 each way.

`irq_test`:

- Interrupts work through the crate's vector table, IRQ stub and `irq::dispatch`, in the
  Non-secure view of the GIC: no unhandled or spurious interrupt in over a minute.
- The MCT local timer of core 0 (ID 152) at 100 Hz: 1000 ticks per 10 s, and the loop wakes
  from `wfi` about as often (999 wake-ups in the first 10 s with nothing touched).
- The console's receive interrupt (UART2, ID 85): one per key typed.
- The keys as wake-up interrupts on both edges, two interrupts per press: volume up and down
  (EINT2-3, combiner group 25, ID 57), home (EINT5, group 26, ID 58), power (EINT18, the shared
  EINT16-31, ID 64).
- The touch screen's attention (EINT14, group 31, ID 63), level low, masked in the handler and
  unmasked after the fingers are read: about 10 interrupts per touch, none while untouched. It is
  low after power-on (F01's interrupt status 0x02) and the first interrupt clears it.
- The touch keys' line (GPH1(3), grouped interrupt 20 of the "right top" block, ID 77),
  falling edge: one per key down and one per key up.

`input_test`:

- `Input::start` brings everything up in 0.31 s (mostly the touch screen's 150 ms and the touch
  keys' start-up and dual detection). Five fingers down and up at once give five downs and
  five ups; keys and touch keys one event per press and release, about 110-210 ms apart.
- Brightness from the volume keys, brush size from the touch keys.
- The display off and on with its supplies (power key) leaves the touch screen working: LDO25,
  which the board file also calls `touch_1.8v_s`, going off and on does not stop it.
- The 20 ms buzz on each finger and key going down (up to four fingers at once) and `v` switching it
  off and on: no touch errors, dropped events or unhandled interrupts with it, although each
  buzz waits in the event loop.

`vibe_test`:

- SBOOT leaves the motor off: LDO14 off but already at 3.0 V (0x2c), the MAX77803's haptic
  `CONFIG2` at 0x82 (LRA, external PWM, divider 128: the kernel's `reg2`), `LSCNFG` 0x2a
  (bit 7 clear), GPB2(0) an input with pull-down. The MAX77803 answers on its bit-banged bus
  (GPK2(0-1)) at 0x66 (`PMIC_ID1` 3, `PMIC_ID2` 3: revision 3) and at 0x48 (haptic `REV` 0).
- SBOOT runs PWM timer 4 (`TCON` 0x00500008, prescaler 1 0x0f, its divider 1/2) and leaves
  timer 0 stopped; setting timer 0's prescaler and divider leaves timer 4's alone. Timer 0's
  input is 16.62 MHz (`aclk_66` 66.5 MHz / 2 / 2), the motor's period 633 ticks (26.3 kHz).
- The motor runs, short, long and in a pattern, and the strength steps are felt from weak at
  10 to strong at 100, from the console and from the volume keys (home buzzes). Switching it on and off takes about 4.9 ms together, nearly all on the
  100 kHz bit-banged bus.

`gps_test`:

- SBOOT leaves UART1's pins on the UART's function (2) with pull-downs, its line unset
  (`ULCON` 0, `UCON` 0x3000, `UBRDIV` 0), its clock from source 9 (`mout_cpll`) divided by
  10; `GPS_PWR_EN` and `GPS_HOST_WAKE` inputs, low: the chip in standby.
- UART1 from the crystal (24 MHz) passes its loopback test at 115200 to 1500000 baud, 921600
  giving 923077 (+0.16 %).
- Powered (`GPS_PWR_EN` high, 250 ms), the chip sends nothing for 3 s at any of 115200 to
  1500000 baud: no byte, no receive error, `HOST_WAKE` low throughout. CTS reads active with the
  chip off and on. It waits for the host.
- Spoken to as the stock `gpsd` does first (its boot ROM: 16 bytes 0x80, then
  `FF 00 FD 00 00 FC`), it answers at 921600 in 23 us: `FE 00 FD 00 00 05 00 02 30 FC`,
  hardware version 0x30020005, one `gpsd` supports.
- The whole boot ROM stage as `gpsd` does it: flow control (echoed), the version, the ROM
  patch (10841 bytes out of `gpsd`, `tools/gps_patch.py`, in 4 blocks: every sum and CRC the
  chip returns right the first time, 164 ms), out of the ROM. 30 ms later the patched firmware
  sends its first packet, framed, CRC right: `07 10 02 01 72 06 30 02 00 05`.
- The stock `gpsd` run on a PC under qemu-arm drives the chip through `gps_test`'s bridge
  (`tools/gps_qemu.sh`, `gps_bridge.py`): the whole start-up and a fix attempt, every byte
  logged and decoded (`gps_log.py`): the protocol's packets and RPCs to read.
- Our own code does what `gpsd` does up to a search: its start-up replayed in 110 ms, every
  packet acked, then 30 s of searches over every GPS PRN and GLONASS channel, 10 slots (59
  searches indoors, none found, no assert). A first try with the patch table's first patch
  (46 KB) made the chip assert at its first GLONASS search (19.0, `ESW_ACQ_FC`); `gpsd` sends
  this chip the second (10.8 KB). The protocol as far as known: [docs/gps.md](docs/gps.md).

`battery_test`:

- SBOOT leaves both bit-banged buses' pins, the fuel gauge's GPK1(4-5) and the MAX77803's
  GPK2(0-1), as outputs driven high: it talks to both chips itself.
- The MAX17048 answers at 0x36: version 0x0012, `CONFIG` 0x761e, that is the kernel's
  `RCOMP0` (0x76) and its alert threshold for 2 % (32 - 2 = 0x1e), set before we start and kept
  by the gauge, which runs from the battery. `VCELL` 0xcce0 is 4097 mV and `SOC` 0xb8f9 92.48 %:
  1/512 % per bit as the kernel has it with the battery model (1/256 would give 184 %).
  `CRATE` follows the load: about -4 to -10 %/h discharging.
- The charger without a cable: `CHG_INT_OK` 0x1d (no `CHGIN_OK`), VBUS below UVLO, charger off
  (`CHG_DTLS` 8), battery good (3). SBOOT's settings: `CNFG_00` 0x05 (charger and buck on),
  fast charge 466 mA, input limit 500 mA, termination 4.35 V.
- With a cable plugged in, within 5 s: `cable 1`, fast charge in constant current
  (`CHG_DTLS` 1), and the cell's voltage up from 4092 to 4196 mV with the charge current.

`thermal_test`:

- SBOOT leaves the four sensors (TMU0-3, `0x10060000` + 16 KiB each) set up but stopped
  (`TMU_CON` 0x10608802, core off), thresholds of its own, interrupts off, the current code 0.
  Their fused trims (`TRIMINFO`) are 52, 52, 41 and 47, all within 16-76, so the kernel's
  fallback of 55 is not used. Started as the kernel starts them (`TMU_CON` 0x10609503), they
  read 48-56 °C idle at 800 MHz, the sensors a few degrees apart.
- The A15 clock as SBOOT left it: APLL M 200, P 3, S 1 (800 MHz), `CLK_DIV_CPU0` 0x03550020
  (the kernel's 800 MHz dividers), `vdd_arm` (BUCK2) 1.000 V, above the kernel's 925 mV for
  800 MHz. That rate is the ceiling: going higher needs a higher voltage, which this crate does
  not set.
- Each rate from 800 down to 200 MHz and back, as `exynos5410_set_frequency_CA15` changes it:
  60-75 µs a step (each step relocks APLL), the cycle counter's rate equal to the
  registers' every time.
- The governor (trips 2, 4 and 6 °C above the 56 °C it started at, hysteresis 3, read every
  100 ms), all four cores busy for 30 s: 600 MHz after 0.1 s at 58 °C, 400 MHz at 60 °C after
  6.3 s, then steady at 58 °C. With the load off (cores 1-3 in `wfe`, core 0 still polling):
  600 MHz at 57 °C, 800 at 55 °C 17 s later. At 800 MHz and 1.0 V a full load only warms the
  chip by 2-4 °C, so the kernel's own trips (80 °C and up) are far away at this rate.
- The ASV fuses: `CHIP_ID3` 0x12060d08, `CHIP_ID4` 0x0000002b, lot N61ZC. A speed group is
  fused (bit 3): A 3, B 0, so group 3, with no voltage offsets. The kernel's table then gives
  the A15s 900 mV at every rate from 200 to 800 MHz (925 at 900, 1.025 V at 1200, 1.1625 V at
  1600). S2MPS11 `RAMP` 0x5f: buck 2 ramps at 12.5 mV/µs, as the board file asks.
- With voltage scaling on, `vdd_arm` goes from SBOOT's 1.000 V to 900 mV (read back from the
  PMIC) and `ARM_EMA_CTRL` from 0x333 to 0x1333 (write assist on). Every rate from 800 down to
  200 MHz and back runs at 900 mV, the cycle counter's rate equal to the registers' each time.
- Four 25 s phases at 800 MHz with all four cores busy, the hottest sensor's mean over each
  phase's last 10 s: 1.0 V 66.4 °C, 0.9 V 65.1, 1.0 V 68.0, 0.9 V 66.5. The phone warms
  through the run, but each 0.9 V phase is 1.3-1.5 °C below the 1.0 V phase before it.
- A restart (`R`) left at 900 mV: SBOOT puts `vdd_arm` back to 1.000 V and `ARM_EMA_CTRL` to
  0x333, so a lowered voltage does not outlive the application.

`kfc_test`:

- SBOOT leaves the A7 cluster's common block and L2 powered (`COMMON_STATUS` 0x60003,
  `L2_STATUS` 0x3, as the A15s'), its four cores off (PMU status 0x90000), KPLL locked at
  600 MHz (`KPLL_CON0` 0xa0960301, `CLK_SRC_KFC` 0x8001, `CLK_DIV_KFC0` 0x03400720), `vdd_kfc`
  (BUCK6) at 1.000 V, and the CPU_STATE words 1, 2, 2, 2.
- The CCI's snoop controls (CCI + 0x4000, + 0x5000) cannot be read from the Non-secure side:
  from an A7 core the read takes an external abort; from an A15 it returns 0 (taken earlier
  for "snoops off") and leaves an asynchronous abort pending (`ISR` 0x100), which wakes the
  core from every `wfi` afterwards, the firmware's own included.
- Powered by its PMU core register, an A7 core's firmware raises `PMU_SPARE2` and waits for
  `SWRESET` (`exynos_power_up_cpu`'s cluster 1 step). After it, cores 1, 2 and 3 reach the pen
  in 0.2-0.5 ms, in any order: MIDR 0x410fc072 (Cortex-A7 r0p2), MPIDR 0x8000010n, 32 KiB L1 D
  and 512 KiB L2, 600 MHz by their cycle counters. Running uncached, each stores its counter
  6-7.4 million times in 100 ms.
- A7 core 0 does not arrive by the pen (its firmware does not raise `PMU_SPARE2`), by the
  switcher's route alone (`CORE_SWITCH` and SYSRAM + 0x18: it sets its GIC word to 1 and
  waits) or by the idle resume route (`C2_STATE`, `DIRECTGO`).
- With the kernel's `bL_power_up` (`kfc::probe_switch`, key `8`): `SMC_CMD_SAVE(OP_TYPE_CORE,
  SMC_POWERSTATE_SWITCH)` from A15 core 0 (it returns 0xfffffffa, its own command), boot mode
  `CORE_SWITCH` (0x10), the core powered, the GIC word 1 after 52 µs and cleared: A7 core 0
  reaches the entry 196 µs after power-on, MPIDR 0x80000100, 600 MHz, while A15 core 0 runs
  on. So all eight cores can run at once.
- With `WAIT_FOR_OB_L2FLUSH` too (0x30, the kernel's `SWITCH` without the CCI; key `9`): the GIC
  word after 50 µs, but the core does not arrive within a second, and about a second later
  the phone restarts into SBOOT by itself: the firmware waits for the outbound cluster's L2
  flush (`SMC_CMD_SHUTDOWN`) and gives up.
- The cluster switch (`switcher`, key `X`), core 0 alone, every other core off: ten switches
  in a row, A15 to A7 and back, each ending with the old core off (PMU status 0x90000, 5-9 µs
  after the new one returns) and a 256 KiB pattern, written just before the switch and dirty
  in the old core's caches, intact on the new one. A15 to A7 takes 3.0-3.1 ms, A7 to A15
  8.3-8.7 ms (the A7 flushes at 600 MHz, the A15 invalidates its 2 MiB L2). The firmware sets
  the inbound GIC word after 60 µs (A7) or 70 µs (A15). On the A7: MPIDR 0x80000100, SCTLR
  0x00c5187f (MMU, caches), GIC interface 4, 600 MHz; a dependent chain of a million
  multiply-adds takes 5.0 ms there, 3.75 ms on the A15 at 800 MHz (3 cycles each on both).
- `SMC_CMD_SHUTDOWN` returns (with its own command, -7) while an asynchronous abort is
  pending: the CCI read above left one, and the A15 then stayed powered in `wfi`.
- The A7 table for group 3 (no offsets fused for the A7, `CHIP_ID4` 0x2b): 950 mV up to
  600 MHz, then 962.5, 1012.5, 1062.5, 1125, 1187.5 and 1250 mV for 700 to 1200 MHz.
  Scaling on at SBOOT's 600 MHz lowers `vdd_kfc` from 1.000 V to 950 mV (buck 6 ramps at
  12.5 mV/µs).
- With cores 1-3 running, every rate from 200 to 1200 MHz and back down, held 200 ms each:
  all three cores measure the rate set (1201 MHz at 1200), `vdd_kfc` reads back the table's
  voltage at each. A change takes 76-78 µs when only S changes or KPLL relocks from above
  MPLL, 320-350 µs with a relock above 600 MHz (the voltage first when rising), 580 µs with a
  relock below MPLL (800 MHz's voltage held meanwhile, then lowered again).
- The A7s' cost (`e`, on battery, A15s at 200 MHz and 900 mV): cores 1-3 alternate between a
  register-only multiply-add loop and `wfe` every 3 s, six times per rate; the cell's voltage
  (MAX17048, 78 µV a bit) sags with the extra current. Busy less idle, so without leakage, in
  battery sag (proportional to power, by the unknown battery and board resistance):
  200 MHz 950 mV 2.45 mV, 400 MHz 5.91, 600 MHz 1.0 V 8.78, 600 MHz 950 mV 8.32, 800 MHz
  1012.5 mV 12.54, 1000 MHz 1125 mV 19.07, 1200 MHz 1250 mV 28.65. Per GHz, against 600 MHz at
  950 mV: 1.14 times at 800, 1.38 at 1000, 1.73 at 1200, as the voltage squared predicts
  (1.14, 1.40, 1.73): dynamic power, C V² f. 950 mV against SBOOT's 1.0 V at 600 MHz: 5 % less
  (the square gives 10 %; the cycles spread ±1 mV). The idle cores ran no blocks, the busy ones
  the expected count; `CRATE` did not follow (the gauge's model filters it).
- The hottest sensor after 30 s busy, against 20 s idle (about 44-47 °C): no change at 200,
  +1 °C from 400 to 800 MHz, +2 at 1000, +3 at 1200. The sensors are not by the A7s: all four
  rise together, by 1-3 °C.

`async_test` (heap and Embassy, A15s at SBOOT's 800 MHz, caches on):

- The heap: 32 MiB, all usable. A `Vec<u32>` of a million pushed one at a time in 8.8 ms
  (it doubles to 1 048 576), a boxed 64 KiB array, a `String` and a `BTreeMap` of 1000 all
  read back right. An allocation of 64 bytes and its free: 578 ns the pair. A request for
  twice the heap returns null and is counted; everything freed, the heap is back to 0 bytes
  used (peak 6 MiB, the `Vec`'s last doubling and the one before).
- Embassy on core 0: timers of 1, 10, 100 and 500 ms wake 17-22 µs late, by `embassy-time`
  and by the MCT alike; 100, 200 and 300 ms awaited together end at 300 ms. The comparator
  reaches the GIC through combiner group 23, source 3: 37 interrupts in the run, none
  unhandled, none spurious.
- Cores 1-3, an executor each, woken by `sev` from core 0's interrupt: 10 timers of 50 ms each,
  11 µs late on average, 12 at most. The job (the primes below 200 000 collected in a `Vec`,
  17 984 of them, sum 1 709 600 813) takes 32 ms on each of the three at once, the same result
  on all; three times on core 0 alone 96 ms, so 43 ms for the three together, channels
  included.

`standby_test` (the S2MPS11's RTC and `standby`):

- The RTC as the stock system left it: `CTRL` 0x02 (binary, 24-hour), `CAP_SEL` 0xF8 (the
  kernel's mark), 2013-01-05 02:10:13, weekday bit 6 (a Saturday, right): the kernel's reset
  date of 2013-01-01, run since. Read twice 2 s apart, it moves 2 s.
- Set to 2026-12-01 15:24:15 (UTC): `WUDR` is clear 2 µs after the kernel's 1 ms wait; the hour
  register holds 0x4F (15 with the PM bit, as `s2mps11_tm_to_data` writes it), and a read 4 s
  later matches the PC's clock to the second.
- Standby on a short press of the power key, the display off with its supplies and the A15s
  from 800 to 200 MHz (900 mV, voltage scaling on), every interrupt but the power key's off in
  the GIC: 10.75 s, 9.93 s of it in `wfi` (92 %; the rest the display off and on and the press
  itself), one wake-up, the press that ended it. Back at 800 MHz, the display on again in
  420 ms. The RTC moved 11 s against the MCT's 10.757.
- With everything in `standby::Options` (touch screen and keys through `Input`, WiFi, cores
  1-3 each running a counting loop): all three cores parked by `PARK_SGI` in their IRQ
  handler, and each loop's longest gap was 16 042 ms, the standby's whole length to the
  millisecond: they stood still throughout and carried on after, none left parked. 16.04 s,
  90 % in `wfi`, one wake-up; the display back in 420 ms, the touch screen and keys in 313 ms,
  both answering touches and the menu and back keys afterwards. The RTC moved 16 s against
  the MCT's 16.047. WiFi: `WLAN_EN` read low before standby as after, since `uart_boot` puts
  the chip in reset before it starts an application.
- With WiFi running (`standby_test` `wifi`): joined in 4.0 s (50 MHz SDIO, channel 11), the
  lease in 2.1 s, pings from the PC answered (2-6 ms). Before standby `WLAN_EN` high and the
  SDIO pins on their function (2); after it `WLAN_EN` low and the pins inputs: the chip held
  in reset, and the PC's pings went unanswered from the moment standby began. Standby 23.3 s,
  94 % in `wfi`, cores parked all of it. Joined again in 3.9 s, the same address in 2.2 s,
  pings answered again.
- In LPA instead of `wfi` (`Options::lpa`, 2026-12-28), cores 1-3 turned off with what they
  were doing kept, the seven power domains off, ended by the SoC RTC's tick after 5 s
  (`Options::wake_after_s`, the console's `t`): 5 of 5, each one sleep, not one wake-up too
  many. The three counting loops carried on where they stood, the display (`init` returned
  `Ok`, 281 ms) and the touch controllers came up again, the eMMC still answers a read. The
  same with `wfi` after them works as before. The power key ended it
  2 of 2 (1.5 and 3.3 s asleep, one sleep each), the picture right to the eye.
  The first try woke every 20 ms: the touch screen's line (EINT14, triggered by a low level)
  falls with its supply, and a pending pin ends LPA though masked at the pin and in
  `EINT_WAKEUP_MASK`. So all pins but the key's are edge triggered meanwhile.

`suspend_test` (2026-12-05, `suspend`; sent over WiFi, read on the console): the phone does
not wake.

- The sleep is entered: the `SMC_CMD_SLEEP` does not return, and a line CPU1 was printing
  stops mid-word a few milliseconds after it, the same place each time.
- Nothing wakes it: the power key (EINT18), the PMIC's alarm (EINT7; its line checked high
  before, the alarm checked awake: the line falls 1-2 s after it is set) and the SoC RTC's
  tick (`WAKEUP_MASK` bit 2, no EINT; its count moves 3277 in 100 ms before). Only a long
  press of the power key brings the phone back, through S-Boot from power-on (`RST_STAT`
  0x100).
- With `INFORM1` left clear, a wake-up that reached the normal world would boot S-Boot again
  (below): its banner never showed, with the eMMC left on or cut (2026-12-28). That does not
  prove the bootloader was never reached: its second stage (BL2) loops without a word if it
  cannot load S-Boot.
- The same as the vendor kernel, checked: the `SYS_SLEEP` column (127 registers, generated
  again from `pmu.c` and compared), the LPI masks, the dummy transitions and the memory power
  registers, the central sequencer, `INFORM0`-`2` (`INFORM0`/`1` in the non-secure SYSRAM
  page, `0x02073008`/`0C`, as `CONFIG_ARM_TRUSTZONE` has them; the PMU's own written too),
  `IROM_DATA2`, the clock sources unmasked, `CLKGATE_IP_GSCL0`, the wake-up masks, the XXTI.
  Added for the tests, without a change: the local power domains off (all seven were on),
  `PS_HOLD_CONTROL`'s enable (S-Boot leaves 0x5300: driven high already), the A15s'
  serialized wake-up and `UP_SCHEDULER` (`exynos_pmu_init`), the boot core's state word
  cleared (`SYSRAM_NS + 0x28`, as Linux's 5420 code does). The PMIC's rails: bucks 1-10 always
  on, LDO 1-4 always on, LDO 5-13 and 17 off with PWREN, as the kernel's `opmode_data` has
  them.
- The non-secure SYSRAM page (`0x02073000`) starts with S-Boot's trampoline for a core
  entering the normal world (in HYP mode): it drops to SVC, reads the core's state word
  (`+0x28 + 4 * core`): `CORE_SWITCH` waits for `+0x14`, `C2_STATE` for `+0x24`; then if the
  PMU's `INFORM1` (`0x10040804`) is not 0 it clears it and jumps to the PMU's `INFORM0`; else
  `RESET` jumps to `0x43E00000` (S-Boot); else it waits for `+0x1C` (the secondary cores'
  entry). The state words as S-Boot leaves them: core 0 `RESET` (1), cores 1-3
  `SECONDARY_RESET` (2).
- MobiCore differs from the kernel too: S-Boot starts it and tears it down before the kernel
  ("MobiCore RTM has been uninitialized"); the kernel starts it again, and its driver asks it
  to be ready to sleep before every suspend (`drivers/gud`, `pm.c`). The monitor's sleep path
  (next) was not seen to check for that.
- The monitor's sleep path, read in `sboot.bin` (I9500XXUHOH6, the phone's version): it saves
  the GIC and the TrustZone controllers, hashes 256 KiB, gates the DRAM PHYs' clocks and waits
  without a limit for PMU 0x291C bits 1-2 to clear, closes the DRAM pads and waits without a
  limit for PMU 0x3004 bit 16, clears the word at `0x02020028`, writes the PMIC's register
  0x0D (0x40 five times, then 0), and `wfi`. If the `wfi` falls through it writes 0xFCBA0D10
  to `0x02020028`, undoes the rest and returns.
- BL2 on a wake-up (PMU `INFORM1` = 0xBAD) sets the PLLs and DRAM up and calls SMC -232, whose
  handler was not found in the monitor: probably in BL1, which is encrypted.
- Measured 2026-12-28, core 0 alone and the watchdog at 5 s:
  - With the SoC RTC's tick already pending at the PMU and the GIC the SMC returns, the
    sequencer not gone down, and the program carries on: the way to the `wfi` and back works.
  - S-Boot prints the PMIC's last four register writes at its start (`MON[n]`), and they
    survive the long press: after each real sleep they are 0x0D = 0x40, 0x40, 0x40, 0x00, the
    monitor's last before the `wfi`. The PMIC's alarm was pending then as well
    (`PMIC_IRQ2` 0x15): it rang, and the chip did not wake.
  - The eMMC's supply cut before the sleep (`eMMC_EN` low, its pins inputs) as
    `dw_mci_suspend` does: no change.
  - The `SYS_AFTR` column in place of `SYS_SLEEP`, through the same SMC (only the cores off;
    clocks, supplies and TOP kept): no wake-up either, so losing the supplies or TOP is not
    needed for the failure. Not a test of Linux's own AFTR, which goes through
    `SMC_CMD_SAVE` and `SMC_CMD_SHUTDOWN` and sets the core's `C2_STATE`.
  - The watchdog did not reset the chip in any of these.
- **The kernel's idle way down wakes** (`Wake::idle`, 2026-12-28): `SMC_CMD_SAVE` and
  `SMC_CMD_SHUTDOWN` with `SMC_POWERSTATE_IDLE`, core 0's state word `C2_STATE`, the resume
  address at `SYSRAM_NS + 0x24` (`exynos_enter_core0_aftr`, `_lpa`). One run each, woken by
  the SoC RTC's tick after 3 s (`WAKEUP_STAT` 0x80000004): with the `SYS_AFTR` column, and
  with `SYS_LPA` (TOP kept, the pads and most clocks down), back in the program each time with
  the MMU, the clocks and the GIC as before. With the `SYS_SLEEP` column and the supplies kept
  it did not come back, and the watchdog reset the chip. Repeated: 5 of 5 (AFTR, then LPA four
  times), the last LPA with the tick off, woken by the PMIC's alarm on its second, 6 s after
  it was set (EINT7, `WAKEUP_STAT` 0x80000001). The power key woke it twice (EINT18, after 14.5 and
  2.2 s), and the alarm after 180 s, to the second.
- What LPA saves (`SAG`, the A15 at 200 MHz, display, WiFi and the power domains off, 5 s a
  state): the cell's voltage is 48.9 mV higher at the end of an LPA than of the `wfi`s
  before and after it (six pairs, 47.5-50.0), and 4.0 mV lower at the end of a busy loop
  (seven, 3.1-6.3). So LPA takes off about 12 times what that loop adds to `wfi`. No
  milliamperes: the battery's resistance is not known. A seventh LPA is left out: the voltage
  fell 160 mV for good between its two `wfi`s, cause not known.
- Found on the way: setting or stopping the alarm set the PMIC's clock back, since `WUDR`
  copies the old time registers to the counters too. `drivers::rtc` now refreshes them first,
  as `s2mps11_rtc_stop_alarm` does: the clock kept step with the PC over the five rounds.
- Unused bits of the PMU's `SYS_PWR` registers read as ones.
- The test no longer writes its report to USERDATA (`SAVE`): that hung, before the sleep, on
  2026-12-28 (the watchdog brought the phone back). Not looked into.
- Found on the way: the PMIC's alarm needs `RUDR` set with `WUDR` (`s2mps11_rtc_set_time_reg`
  with `alarm_enable`); without it the alarm written is never compared (`drivers::rtc`).

`audio_test` (the WM5102 codec on SPI2, `drivers::{spi, wm5102}`):

- As SBOOT leaves it: the codec's supply, LDO2, on at 1.8 V; SPI2's registers all zero, its
  pins GPB1(1-4) inputs; the codec's `/RESET` (GPJ2(1)), `LDOENA` (GPJ1(5)) and interrupt
  (GPJ1(4)) inputs with a pull-down: the codec held in reset, its DCVDD off. `sclk_spi2`'s source 7
  (EPLL), ratio 1.
- `Wm5102::power_up`: `sclk_spi2` from the crystal (ratio 2), a 6 MHz bus in mode 0; `/RESET`
  low, `LDOENA` high, 1.5 ms, `/RESET` high, 1 ms: register 0 reads 0x5102, the revision 2
  (rev C), `BOOT_DONE_STS` set at the first poll. 2.7 ms in all.
- Registers 0x00-0x1F: 0x08 (`CTRL_IF_SPI_CFG_1`) 0x0019, 0x09 0x0001, 0x1B-0x1E 0xFFFF,
  0xFFFF, 0xEC1E, 0xFFFF, the rest 0. Register 0x681 (a mixer gain, default 0x0080) written
  0x0082 and back to 0x0080, each read back the same.
- Powered down (`/RESET` and `LDOENA` low) the ID reads 0; powered up again, 0x5102 rev 2 in
  2.7 ms.
- `CLKOUT` (`PMU_DEBUG`) as SBOOT leaves it: 0, source 0 (not the crystal, 16), output
  enabled; the MCLK pad's drive register (`GPIO_LB` + 0x16C) 0. Set to 0x1000 and 0x4. The audio power domain is on
  (configuration 7, status 0x60007).
- `Wm5102::boot`: the rev B and output power patches, the hardware patch (FLL1 free-running
  good after 2 ms, the write sequencer done at the first poll), the rest of the probe: 3.5 ms.
  Register 0x19's bit 0, which the patch sets, outlives `/RESET` and the SoC's restart: the
  next power-up gets no `BOOT_DONE_STS` (5 ms waited in vain) and must not wait for it, as
  `arizona_dev_init` does not.
- `Wm5102::start_sysclk(48000)`: FLL1 from MCLK1 (24 MHz) to 24.576 MHz: N 8, θ/λ 24/125,
  reference divided by 2, output by 4 (a 98.304 MHz VCO), gain 4, as `arizona_calc_fll` gives;
  locked and its clock good at the second read (2 ms), 1.8 ms in all. SYSCLK 0x0244 (24.576 MHz
  from FLL1, on). With `CLKOUT` off FLL1 does not lock in 250 ms, and the pins below stay
  still; on again, it locks in 2 ms.
- `Wm5102::set_aif1(48000, 16)`: BCLK 1.536 MHz (index 11), 32 BCLKs a frame, slots and words
  of 16 bits, I2S, BCLK and LRCLK masters (AIF1 0x500-0x508: 0x2b with the forced clocks, 9,
  1, 0, 2, 0x20, 0x20, 0x1010, 0x1010).
- With the clocks forced out and GPZ as inputs, sampled 538 times a millisecond for 20 ms:
  GPZ(2), LRCLK, 1928 edges, 48 000 Hz; GPZ(0), BCLK, changes at 98 kHz, BCLK's 1.536 MHz
  aliased by the sampling; GPZ(1) and 3-6 still. Unforced, with no channel on, both still.
- `SAMPLE_RATE_1_STATUS` (0x10A) and its neighbours read 0x11 right after `start_sysclk`,
  whatever sample rate 1 and 2, SYSCLK's enable or AIF1's receive channels are set to; once
  the speaker path has played, 0x10A reads 3 (48 kHz). Linux never reads them.
- The speaker path (`Wm5102::{route_aif1, set_output}`, `Output::Speaker`): OUT4L's mixer inputs 1
  and 2 from AIF1RX1 and AIF1RX2 at -6 dB each (0x6B0-0x6B3: 0x8020, 0x74, 0x8021, 0x74; bit
  15 reads set), AIF1's receive channels 1-2 on (0x51A 3), OUT4L on (0x400 0x80), its digital
  volume unmuted (0x429 0x74, -6 dB). Raw status 3 goes from 0x2004 (HPDET, FLL1 lock) to
  0x2044: `UNDERCLOCKED_STS` too, which stays set with every one of those turned back off, and
  while the speaker plays. Raw status 8 (0xD26) reads 0x0008, the ASRC's underclock: ASYNCCLK
  is off, which nothing here uses; AIF1 is not underclocked.
- The audio subsystem's clocks as SBOOT leaves them: `ASS_CLK_SRC` 0 (the crystal), `_DIV` 0,
  `_GATE` 0x1FF (all open).
- I2S0 out of reset is not: until `I2SCON`'s bit 31 (`CON_RSTCLR`, `QUIRK_NEED_RSTCLR`) is
  set, its FIFO flags read 0 and the first write to `I2STXD` holds the bus for good, running
  or not (the watchdog restarted the phone each time). Set, the FIFO takes 63 frames (`TXFIFO
  _FULL` at the 64th write), and a 2 s tone, the CPU keeping the FIFO full, sends 47 998
  frames a second, the codec's LRCLK, with no underrun.
- Heard from the bottom speaker: the codec's own tone generator (mixer source 4, register 0x20
  bit 0). The 1 kHz tone from I2S0 was not: an earlier note here that it was heard mistook the
  tone generator for it. What the codec received from I2S0 was silence (below).
- Loopback, AIF1TX1 fed from the tone generator or from AIF1RX1, I2S0 receiving: 2398 frames
  in 50 ms, every one zero; GPZ(3), I2S0's data in, never high, GPZ(4), its data out, toggling.
  The AIF1 registers all as Linux leaves them. The data lines do not run from I2S0 to the
  codec: the Audience ES325 sits between them (`board-universal5410-2mic.c`, the schematic's
  `MM_2MIC_I2S_DI`/`DO` and the ES325's ports A-D), the clocks going past it, and passes
  nothing until booted and told to.
- The ES325 (`drivers::es325`) answered nothing at first (HS-I2C0 at 0x3E, a timeout): its 1.1
  V core supply, `V2MIC_1.1V`, is the PMIC's LDO23 (`s2m_ldo23_data`, always on in Linux),
  which SBOOT leaves off (0x10: off, 1.2 V). On at 1.1 V: reset, the boot command acknowledged
  (0x01), the 181 632 bytes of `es325_fw.bin` in 1 KiB writes in 4.04 s at 400 kHz, the sync
  acknowledged (0x0000) on the first attempt, the two passthroughs (0x80520048, 0x8052005C)
  acknowledged, then sleep: 4.07 s in all. `CLKOUT` stays on.
- Then the loopback returns what I2S0 sends: from AIF1RX1, a left-only sine comes back at
  ±16 384 in the left half of each frame and a right-only one as zeros; from AIF1RX2 the other
  way round. The tone generator comes back at full scale. GPZ(3) toggles.
- DMA (`I2s::start_idma`): I2S0's secondary FIFO fed by its IDMA from a 4096-frame ring at the
  start of the audio subsystem's RAM (0x03000000), refilled by the CPU every 20 ms from the
  play position, a level interrupt flag every 1024 frames. 5 s: 240 855 frames, 48 103 a
  second, 223 level flags, no underrun, the CPU never behind; the refills took 7.2 % of a core,
  the longest 2.3 ms. Heard from the speaker, 1 kHz.
- Volume and mute while it plays (`Wm5102::{set_volume, set_mute}`, the update bit on the last
  register): muted and back, then three steps of -3 dB, each heard.
- The headphones (`Output::Headphones`: OUT1L and OUT1R from AIF1RX1 and AIF1RX2 at 0 dB, their
  digital volume -20 dB, 17 ms after the enable): heard, but with a 4-pole headset that plays
  stereo elsewhere a left-only tone is as loud in both ears as a right-only one, also with
  OUT1R off, and the same tone on both channels much quieter: the headset's ground return is
  open, its two earpieces in series between HPOUT1L and HPOUT1R. The codec's side checked:
  `OUT1_MONO` clear (0x410 0x6080), the mixers as above. No change with codec GPIO3 (Linux's
  `hpdet_id_gpio`) driven low, the mic-detect clamp as Linux sets it (GPIO5 an input, 0x2A2 9),
  `ACCDET_SRC` either way, or jack detection on (0x2D3 1: JD1 then reads the plug in). Not
  found yet: whether the headset is OMTP-wired, or what grounds the jack under Android.

`emmc_test`:

- SBOOT leaves DW MMC channel 0 usable: clock gate open, card clock on (`CLKDIV` 1, `CLKSEL`
  0x03020001), 8-bit bus (`CTYPE` 0x10000), `VERID` 0x241a (so the FIFO is at 0x200), a 64-bit
  FIFO, DMA and interrupts off. The card answers `CMD13` at address 1 in its transfer state
  (0x900); address 2 gets no response.
- `EXT_CSD`: 30777344 blocks (15028 MiB), revision 7, `PARTITION_CONFIG` 0x48 (boot from boot
  partition 1, reads from the user area), `HS_TIMING` 1, boot partitions of 4 MiB. `BUS_WIDTH`
  reads 0 although the bus is 8 bits wide.
- Block 0 is a protective MBR (type 0xEE); the GPT's header and entries check out: 21
  partitions, from BOTA0 at block 8192 to USERDATA, 9160 MiB from block 12009472.
- The first MiB of EFS, m9kefs1-3, CARRIER, PARAM, RECOVERY, RADIO and PERSDATA reads the same as
  the dumps in `galaxy_s4` (zlib CRC-32). BOOT's is `uart_boot.img` padded with zeros, as
  flashed.
- BOOT whole (8 MiB), MMU and caches on: polled through the FIFO 635 ms (12.6 MiB/s, the CRC
  included); through the IDMAC 249 ms in 64 KiB commands, 240 ms in 1 MiB ones (33 MiB/s),
  the same CRC; the reads alone 144 ms (55 MiB/s), the CRC alone 94 ms. `FIFOTH` 0x20100010 as
  SBOOT leaves it, 0x503f0040 for DMA (bursts of 64 words, a 128-word FIFO). 55 MiB/s is more
  than an 8-bit bus at 52 MHz moves in single data rate (49.6 MiB/s), so SBOOT probably leaves
  the bus in DDR (not checked). The card is in its transfer state after, every time.

`ext4_test`:

- USERDATA held Android's ext4 (label empty, last mounted at `/data`, 2344956 blocks of 4 KiB,
  incompat 0x242, ro_compat 0x13): `Foreign`. After `F`, formatted in 2621 ms (17574 blocks of
  4 KiB written, 26 MiB/s: the inode tables and the journal), mounted in 2 ms: 2344960 blocks,
  147456 inodes.
- 8 MiB written and synced in 300 ms (27 MiB/s), read back and compared in 256 ms (31 MiB/s),
  the same; the check finds 0 problems; no card error.
- `uart_boot` built with `UART_BOOT_BUILT_IN=0` (265 KB instead of 887) reads
  `system/wififw.bin` (617552 bytes), `wifinv.txt` (2905) and `wifi.txt` (29) from USERDATA,
  saved there by `POST /system/<NAME>`, and joins with them: an address 5.9 s after the chip's
  power-on, as with the files built in.
- The next start: the label `exynos5410`, `Ours`, mounted without a question in 13 ms,
  `/boot_count` 2, the file the same. Marked unclean, as `r` had synced but not unmounted; it
  now unmounts before restarting.

`wifi_test`:

- SBOOT leaves the WiFi chip off (`WLAN_EN` GPJ2(2) an input, low), its SDIO pins inputs, and
  DW MMC channel 1's gate open but the controller unused. Powered as the kernel does (`BT_EN`
  raised 100 ms first, the B0 workaround), the card answers `CMD5` (OCR 0xffff00, 3 functions)
  and `CMD3` (address 1); the CIS gives vendor 0x02d0 (Broadcom), device 0x4335.
- The chip ID register reads 0x16014335: a BCM4335, revision 1 (B0, so `bcmdhd_sta.bin`, not
  `_a0`), on an AXI backplane. Its core table lists 8 cores, among them chip common (rev 43),
  802.11 (rev 44), the ARM Cortex-R4 (0x83e, rev 1) and the SDIO core (rev 15); no internal
  memory core, the R4 has its own RAM.
- The card clock from the 24 MHz crystal: 400 kHz and 12 MHz, 1 and 4 bits, all read the CCCR
  by `CMD53` as `CMD52` does, and the chip ID.
- 4 bits needs the channel's other pins as the kernel sets them, D4-D7 (GPD1(4-7)) on function
  2 above all. With them inputs, as SBOOT leaves them, every 4-bit read starts four clocks early:
  the bytes arrive two late after `ff f0`, with a data CRC and end-bit error. A trace of GPC1
  through its `DAT` register (which shows the pads also on function 2) has the card sending a
  clean block; `CLKSEL` phases, `UHS_REG`, `DDR200_RDDQS_EN` and pull-ups change nothing.
- The firmware (`bcmdhd_sta.bin` of Android 5.0.1, 617552 bytes, and `nvram_net.txt`, 1808 bytes
  packed) loads and runs: the Cortex-R4 halted, its RAM 768 KiB at 0x180000 (from its TCM
  banks), written at 4.3 MiB/s and read back at 4.5 MiB/s (4 bits, 12 MHz, polled), the reset
  instruction at 0, the halt released. Function 2 is ready 90 ms later, the mailbox says
  protocol 4 and firmware ready (0x40008), and the console reads `RTE (USB-SDIO-CDC)
  6.30.171.24.64 (B0 Station/P2P) on BCM4335 r1 @ 37.4/160.2/160.2MHz`, then the 802.11 driver
  up 59 ms after start. PMU revision 18.
- Commands over function 2 (SDPCM frames, BCDC): `WLC_GET_VERSION` answers 2 in 258 us (152
  us the second time); `ver` is `wl0: Mar  5 2015 16:46:55 version 6.30.171.24.64 (B0
  Station/P2P)`; `cur_etheraddr` is the chip's own 40:f3:08:c4:dd:05. This
  firmware refuses `cisdump` and `otpdump` (-23, `BCME_UNSUPPORTED`), so the stock kernel's CIS
  check also fails here and it falls back to the default NVRAM, which is the one used.
- A scan (`escan`, the firmware's defaults) of all channels: the radio ready in 59 ms, the scan
  done in 2.56 s with 25 results, 11 access points on 2.4 GHz (channels 1-12) and 5 GHz (36,
  40, 100), from -56 to -90 dBm, all WPA2.
- Joining a WPA2-PSK network with the handshake on the host (the 4412 crate's supplicant): the
  key from the passphrase in 75 ms (PBKDF2, 4096 rounds); then auth, assoc and link events,
  messages 1 and 3 answered, both keys handed over, connected in 518 ms on 2.4 GHz (channel 11)
  and in 685 ms on 5 GHz (channel 40).
- Traffic both ways, encrypted with those keys: of 4 DHCP DISCOVERs sent over 10 s (channel 40,
  -51 dBm), 3 got an OFFER of 192.168.88.160 from 192.168.88.99, the first 2.0 s after joining;
  the router's 4 ARP probes for that address came too (7 frames, 2010 bytes).
- IP over smoltcp 0.14 (`wifi_device`), joined on channel 11 at -53 dBm: a DHCP lease of
  192.168.88.160/24 2.17 s after joining; the router answers 4 of 4 pings in 2.1-7.4 ms, and
  8.8.8.8 4 of 4 in 55-58 ms; `GET /` from 1.1.1.1 over TCP connects in 5 ms and gets
  `HTTP/1.1 301 Moved Permanently`, 381 bytes, in 13 ms. A PC on the network pings the phone
  (4 of 4, 3-8 ms) and reads its page on port 80.
- SDIO at 50 MHz, high speed: SBOOT leaves EPLL configured but off (`EPLL_CON0` 0x00b00205);
  started at the kernel's 400 MHz (P 3, M 200, S 2) and divided by 4, it gives the controller
  100 MHz and the card 50 MHz. The firmware is then written at 17.4 MiB/s and read back at
  11.5 MiB/s (4.3 and 4.5 at 12 MHz), and the whole path above works the same.
- `uart_boot` over WiFi: 6.1 s from the chip's power-on to an address (joined on channel 40,
  -50 dBm); `hello_world` (49404 bytes) by `POST /boot` in 13 ms, 3.7 MiB/s, CRC OK, then
  started as from the UART. Under a TCP upload the firmware glooms frames whatever `bus:txglom`
  says: a descriptor on channel 3 then a superframe of 3 or 4 frames (4704, 6272 bytes), and up
  to 29472 bytes when the host is slow to read; with a 64 KiB buffer they are split, 0 bad
  frames. Before, a superframe larger than the buffer was refused, NAKed and sent again as it
  was, without end.
- A byte-mode `CMD53` of 64 bytes from function 0 gets no data (its block size is the limit);
  the host then refuses commands until it is reset, which it now does after any failed
  transfer.

`gpu_test` (the PowerVR SGX544MP3, phase G0):

- As SBOOT leaves it: `vdd_g3d` (S2MPS11 BUCK4) on at 1000 mV; the G3D power domain on
  (`G3D_CONFIGURATION` 7, `STATUS` 0x00060007); VPLL off (`VPLL_CON0` 0x00b00205), `mout_g3d`
  on CPLL, the `_sub` muxes on the crystal. The master answers: `CORE_ID` 0x01191301 (0x0119,
  3 cores, system level cache), `CORE_REVISION` 0x00010105 (1.1.5).
- VPLL started at 350 MHz (P 3, M 175, S 2) and routed undivided: `sclk_g3d_core` 350 MHz.
- SBOOT leaves `MASTER_CLKGATECTL` (0x4004) at 0: the cores' clocks are off, and any access to a
  core's registers stops the bus. `libsrv_init.so`'s init script part 1 (`MASTER_CORE` 2,
  0x4020 = 0x2AA, 0x4004 = 0x2A), which the kernel runs before the reset, turns them on.
- Then the MP reset as `sgxreset.c` does: all three cores give the same `CORE_ID` and
  revision as the master; `MASTER_SOFT_RESET` 0, the system cache set; each core's
  `CLKGATECTL` 0x002aaaaa, `CLKGATECTL2` 0x0a8a8aaa, `BIF_CTRL` 0, `BIF_FAULT` 0.
- 0x0..0x4000 broadcasts writes to the cores (`CLKGATECTL` written at 0x0 reads back in all
  three banks); a read there stops the bus. The cores' own registers are at `0x8000 + n *
  0x4000`.
- The GPU's MMU (`drivers::sgx_mmu`): SBOOT leaves `BIF_CTRL` at 0xef600, most requestors
  bypassing the MMU. With a page directory of ours in all eight directory lists, `BIF_CTRL` 0,
  and the EDM started (`EVENT_KICK2` on core 0, as the kernel starts the microkernel) at a PDS
  program at 0xf2001000 in the kernel code heap: with nothing mapped, core 0's BIF faults at
  exactly that page (`BIF_INT_STAT` 0x000d2000: requestor bit 13, type 5; `BIF_FAULT`
  0xf2001017: directory list 7, the EDM's). With the page mapped to a page of zeros, it reads
  through it and faults at the next one, 0xf2002000, type 1 (the table there, the entry not).
  So the GPU walks our tables in DRAM, and fault type 5 is a missing directory entry, 1 a
  missing table entry.

`gpu_uk_test` (phase G2, the stock microkernel, `drivers::sgx_uk`):

- The microkernel (0x12120 bytes), the slaves' (0x2be0) and twelve PDS and USE programs in the
  kernel code heap at 0xf2000000, patched as `libsrv_init.so`'s `SGXInit` does; the CCB, host
  control, TA/3D control, HW perf and signature buffers and the clear-clip workaround's in the
  kernel data heap at 0xf4000000: 308 KiB at 0x58000000, two page tables. Init script part 2
  in full, then `EVENT_KICK2` on core 0.
- `HostCtl.ui32InitStatus` is 1 (`PVRSRV_USSE_EDM_INIT_COMPLETE`) 633 µs after the kick. No BIF
  fault, no assertion (`ui32AssertFail` 0), the CCB's read and write offsets equal. The
  microkernel runs: its timer counts (`ui32TimeWraps` 0x1e by the report, core 0's
  `EVENT_STATUS` shows the timer), and it has moved core 0's event PDS program from
  `INIT_PRIM1` to the events program (0x8a68 = 0xf2020000, data 6), as patched into it at +0x19b0
  and +0x19c0.
- A first command through the kernel CCB (`SGXMKIF_CMD_GETMISCINFO`, handler 0x2e1, the
  buffer's address in `ui32Data[1]`, `EVENT_KICK` on core 0): answered in 65 µs. The
  microkernel reports the hardware's `CORE_ID` 0x01191301 and `CORE_REVISION` 0x00010105,
  built for core 544 revision 1.1.5, DDK 1.10 build 2359475, build options 0x2036a418 (the
  same as `libsrv_init.so`'s). The CCB's offsets are then 1/1, and it has raised two host
  interrupts (`ui32InterruptCount` 2, `ui32InterruptFlags` 0x4, `INTERRUPT_IDLE`).
- The GPU's interrupt (GIC ID 149, SPI 117) taken and cleared: both of those interrupts
  arrive (2 taken, as the microkernel counts), each with `EVENT_STATUS` 0x4000 (SW event),
  cleared through `EVENT_HOST_CLEAR`. The events show in the window below 0x4000 (0x12c reads
  0x80004000), not in core 0's copy (0x812c: only the timer bit, its `EVENT_HOST_ENABLE` 0);
  reading there is safe once init script part 1 has run. Reading core 0's copy instead left
  the line up and the core stuck taking it.
- With the MMU off (as in `gpu_test` and `gpu_uk_test`) the buffers are written at their
  physical addresses; through DRAM's uncached view at 0xc0000000 nothing arrives, as that view
  exists only in the MMU's table. `gpu_render_test` turns the MMU and caches on and reaches
  the buffers through that view: the same renders, the source drawn and the framebuffer
  cleared in 51 ms instead of 2.6 s. The checks read both surfaces through the cache (the
  framebuffer's lines invalidated after the render): 0.3 to 0.7 s a scene, 1.4 to 1.8 s with
  96 triangles, the whole run 16 s instead of minutes.

`gpu_render_test` (phase G2, a render, `drivers::sgx_render`, [gpu-render.md](docs/gpu-render.md)):

- A render context with a per-context parameter buffer (0x40000 bytes + 0x22000, 98 pages,
  its EVM free list), its TA CCB, a render target of the screen's 1080 × 1920 (2 RT data, 2 × 2
  macro tiles of 20 × 32 tiles), and the programs of an empty scene as `libGLESv2` makes them:
  the VDM stream (state update, dummy states, terminate), the background object whose pixel
  program samples a source surface through the TAG, and the end-of-tile pixel event that
  writes each tile through the PBE into the bootloader's framebuffer (0x67000000, mapped into
  the GPU's general heap). 9.3 MiB of GPU memory, most of it the source; 13 page tables.
- One `SGXMKIF_CMDTA` in the TA CCB and `SGXMKIF_CMD_TA` in the kernel CCB: the TA and the 3D
  pass complete 6 ms after the kick (the microkernel's two status words arrive together), and
  every one of the 2073600 pixels on the screen is the source's: the pattern is on the screen
  (cleared to magenta before). Again into the other RT data: the same. No BIF fault, no
  assertion; `ui32CompleteCount` counts the renders, the RT data's `ui32CommonStatus` becomes
  0x11.
- Two values GLES does not need: `ISPIPFMisc` bit 8 (process empty tiles, as the transfer
  queue sets it; without it, with nothing in the TA stream, the ISP skips every tile and the
  screen stays magenta), and kick flag 8, a known colour space (without it the render is Z
  only: 768 pixels right). The status words and the framebuffer are mapped cache consistent.
- The microkernel fills `HWRenderDetails.ui32RenderFlags` itself, the TE initialises the
  region headers (to 0x04000400, empty), and no TA/3D dependency sync object is needed.
- The first triangle: the VDM stream of the same scene with an MTE state block, its copy
  program, and a primitive block of three 16-bit indices before the terminate, as
  `libGLESv2`'s `SendClearPrims` draws its clear (the program words taken by running GLES's
  generators under an emulator). Vertices (540, 240), (1000, 1600), (80, 1600) over the copied
  source: all 618024 pixels more than 2 pixels inside it changed, all 1440376 more than 2
  outside are still the source's; done 6.3 ms after the kick, 13 parameter buffer pages used,
  no fault. The colour is flat, vertex 0's (as the clear's state asks), and byte 0 of the
  packed colour is red: `0xff0000ff` shows as 0xff0000.
- Gouraud shading and the viewport transform: the colour iterated with GLES's varying
  iterator word (0x0fc0a00f; the clear's is flat), and positions as normalised device
  coordinates through the MTE's viewport state (an 880 × 1200 viewport at (100, 300), MTE
  control 0x88000). A red, green and blue triangle: all 424372 pixels inside within 1 in each
  channel of the barycentric blend, the centre 0x555555, through the viewport too; every
  pixel outside untouched. The iterator needs 0x02000000, the last iterator's flag: without
  it the 3D pass never completes.
- Depth and two triangles in one kick: the ISP's depth test (ISP A's compare and write bits,
  the tile's depth on chip, no depth buffer). A near red triangle drawn before a far blue
  one: the blue one on top without the test, the red one with `less`; tilted through each
  other, they meet along the predicted line. Every checked pixel as a reference rasteriser
  has it (485314 of the triangles, 1567843 of the source).
- A vertex program of our own: `drivers::usse` encodes `limm`, `mov` and the SGX544's vector
  `vmad` (two single-precision lanes), each checked at compile time against `libusc`'s
  assembler run under an emulator. The program rotates, scales and moves the triangles
  before the viewport, with its 8 temporaries in the PDS task control and the primitive
  block. Turned 30° and scaled 0.7 (Gouraud), and the intersecting pair turned −20°:
  every checked pixel where the reference rasteriser puts it.
- A pixel program of our own: the colour iterated as four floats, a per channel scale and
  bias by `vmad`, packed back to bytes by the vector `vpcku8f32` (also checked against
  `libusc`); its temporaries in the pixel PDS task control and the MTE state's DMS info.
  Unchanged, graded channel by channel together with our vertex program, and inverted over
  the depth test: every checked pixel as the reference rasteriser has it.
- A texture sample of our own: the pixel program samples the source with `smp2d` and waits
  with `wdf`, the TAG state put in secondary attributes by a PDS program of direct writes,
  the coordinates carried by the vertex colour. The source mirrored onto a triangle, and
  turned 30° with it by our vertex program: every checked pixel the right texel (worst error
  1), 6.3 ms a render. The end of a USSE program is `libusc`'s flags-1 bit 17, not bit 2 as
  first named (a program ending with bit 2 hangs the 3D pass). The pixel DMS info is now
  `CalculatePixelDMSInfo` ported as it is.
- Many triangles in one primitive block, as `glDrawElements` draws them: one state update and
  one block of 288 16-bit indices over 63 shared vertices (a 6 × 8 grid of quads, `Mesh`).
  The grid, the grid turned 30° by our vertex program, and the grid sloping in depth under the
  near triangle: every checked pixel right (worst error 1), 6.5 ms a render. The colour is
  iterated at each pixel's top left corner, not its centre (the reference rasteriser off by 3
  where the colour changes 2.7 a pixel, exact at the corner).
- Uniforms in secondary attributes, as GLES loads them (`WritePDSUSEShaderSAProgram`): the
  values in GPU memory, a PDS program that DMAs them into the secondaries (for the pixel
  program, its secondary program; for the vertex program, a secondary update in the VDM stream
  before its primitive block), and `vmad` reading them in place of the `limm` constants. The
  vertex transform and the colour transform are now one program each for any values, with 2
  and 4 temporaries instead of 8 and 12. All 16 scenes as before: every checked pixel right,
  the same pixel counts, worst error 1.
- Texture coordinates as their own varying, as GLES2 links them: a vertex of x, y, z, colour,
  u, v (24 bytes), the vertex program writing u and v after the position, the MTE state's
  output and texture coordinate selects for one 2D coordinate, and an FPU iterator for it on
  the pixel side, which the `smp2d` samples at. With the vertex colours scrambled so that a
  sample at the colour would show: the mirrored source, the same turned 30°, and the whole
  source mapped over the 96-triangle grid turned 30°, every checked pixel the right texel
  (worst error 1); the other 14 scenes as before.
- Depth kept across renders: a depth buffer (32-bit float a pixel, in 4 KiB tiles) that the
  ISP stores at the end of a render and loads at the start of the next, through `ZLSCtl` and
  render flag 0x80. A near triangle drawn and its depth stored; then, in a render of its own
  that loads that depth, a far triangle hidden exactly where the near one was, though the near
  one is not drawn again: every checked pixel right, and the buffer holding the near and far
  depths. A render with a depth buffer leaves the tiles no triangle reaches alone, as GLES
  does: processing them faults one of the three cores at tile (127, 127). About 6.5 ms a
  render. See [docs/gpu-render.md](docs/gpu-render.md).
- The colour and a texture together (GL_MODULATE): the colour and the texture coordinates as two
  varyings, so two FPU iterators in the pixel PDS program, each with its size in words. The
  texel is sampled packed, unpacked to floats by the vector `vpckf32u8`, multiplied by the
  colour and packed back. The whole source over the 96-triangle grid turned 30°, each corner
  its own colour: every checked pixel right (328120, worst error 1), 6.5 ms a render; the
  other 17 scenes and the depth renders as before. See [docs/gpu-render.md](docs/gpu-render.md).
- A render a frame: an animation of 240 frames, the textured and modulated grid turned a little
  further each, every frame's scene (programs, state, vertices, uniforms) built anew in GPU
  memory that is handed back once the frame is rendered (`Memory::mark`/`release`: 25 pages a
  frame, unmapped and the BIF's caches invalidated with the next kick). Each frame waits for
  its own status value asleep in `wfi`, woken by the GPU's interrupt. 183.7 frames a second:
  0.45 ms to build a frame, 5.0 ms to render it (worst 5.5); frames 0, 1, 80 and 239 checked,
  every checked pixel right (worst error 1). The animation's own render context and target
  cleaned up afterwards (`SGXMKIF_CMD_CLEANUP` for the RT data set, the context and its PB,
  71 µs all three) and their 277 pages handed back, GPU memory in use as before the animation;
  then the first context's copy again, pixel exact. See [docs/gpu-render.md](docs/gpu-render.md).
- A program cache: every program that is the same for any scene (the six kinds of vertex and
  pixel program, the pixel PDS programs, the state emits, the dummies) put in GPU memory once
  (`sgx_render::Programs`), the pixel event, background and terminate once per target and
  surfaces (`Output`), and what a frame owns packed several to a page (`sgx_mem::Packed`).
  The animation again: a frame built in 108 µs instead of 447, in 4 pages instead of 25, 195.9
  frames a second; the whole test in 17740 KiB of GPU memory instead of 19820. Every check
  as before (the 18 scenes, the depth renders, frames 0, 1, 80 and 239), and the panel at 10 %
  brightness (25 nit) for the tests now.
- No tearing: the animation double buffered. Each frame is rendered into the buffer not on
  screen (the bootloader's framebuffer and a back buffer in GPU memory, in turn), then the
  window flipped to it: `fimd::Window::set_buffer` writes the start and end under
  `SHADOWCON` protect, as `s3c_fb_pan_display`, and the controller takes them at the next
  vertical sync; the CPU sleeps until it on FIMD1's frame interrupt (combiner group 18, source
  5). Read back from `SHD_VIDW_BUF_START` (the address being scanned): 0 of 240 frames
  rendered into the buffer on screen, every flip taken by the very next vertical sync, and
  every interval between flips one vertical sync, 16681 µs (16681 to 16682), 59.9 flips a
  second. Frames 0, 1, 80 and 239 checked in whichever buffer they went to, pixel exact as
  before; the window back on the framebuffer afterwards.
- Two frames in flight: the next frame built and kicked while the GPU renders the one before,
  so that its TA runs beside the 3D pass before it. Each render has its own RT data, render
  details (three a target, used in turn, as `SGXAddRenderTarget` makes them), status words and
  frame memory (`sgx_mem::Arena`, one for each frame in flight, reset once its frame is done:
  nothing mapped or unmapped a frame); `kick` refuses a third (`Error::Busy`). Unshown, as
  fast as the GPU goes: 206.9 frames a second one at a time, 223.7 with two in flight; the
  grid drawn 16 times a frame, 178.8 against 201.5. Shown and triple buffered (two back
  buffers and the framebuffer): every flip one vertical sync after the last, 59.9 a second,
  none into the buffer on screen. Frames 1 and 239 of each of the five runs pixel exact.
- The assembler (`exynos_5410_usse`, on the host, no phone): 33 instructions (`mov`, `limm`,
  `vmad`, the two-source vector ones, `vrcp`/`vrsq`/`vlog`/`vexp`, `vpcku8f32`, `vpckf32u8`, the texture
  samples `smp1d/2d/3d` with their bias, replace and gradient forms and F16/C10 coordinates,
  `wdf`, `phas`, `emitstate`, `emitvertex`) with predicates, modifiers, swizzles and repeats.
  Over 100000 random instructions per check through it and through `libusc`'s assembler:
  every one both accept encodes to the same words, none it accepts is rejected there, and
  each prints and parses back to itself. The two GPU programs above are now assembled from
  text, to the same words as before. `usse check FILE` has `libusc` assemble each line of a
  program too (the uniform-reading lines above agree).
- A predicate set by a test and used, on the GPU: a pixel program of six instructions,
  `vadd.t<cond> _, p0, pa0, -pa2` (red − blue of the colour iterated as floats into p0, the
  difference not written), `limm pa0, #0` and `p0 limm pa0, #0xffffffff`. For each of the six
  conditions (gt, ge, eq, lt, le, ne), a Gouraud triangle where red − blue goes from −255 to
  255 and a flat one where it is exactly 0: white where the condition holds, black elsewhere,
  every checked pixel right (484454 a scene, worst error 0; within 2/255 of zero not checked).
  The conditions are those libusc's `setp` gives, as read from its assembler: measured to do
  what they say, zero included. The other 18 scenes and the animation as before.
- Branches and labels: `br` (relative) and `ba` (absolute), labels resolved by the assembler,
  100000 more random instructions the same as `libusc`'s. On the GPU, the same six conditions
  with the black skipped by `p0 br done` instead of a predicated `limm`: every checked pixel
  right in each (484454, worst error 0), though p0 differs between the pixels of one task and
  across the Gouraud triangle (a predicated branch is taken pixel by pixel). The animation,
  which runs none of the new programs, became 1.6 % slower (203.6 frames a second one at a
  time against 207.0 for the build before, run again the same day; 4 % with the new programs
  allocated before the vertex programs): not understood.
- The bitwise instructions: `and or xor shl shr asr rol`, the second source complemented
  (`~`) or an immediate of 16 bits rotated, 134000 random ones the same as `libusc`'s. On
  the GPU, one pixel program with all seven on the packed colour (red kept, green 255 − blue,
  blue's top bit spread over blue): 480355 of 480355 pixels right, worst error 1. On the way:
  the packed colour holds red in byte 0 and the PBE swaps it into the framebuffer's byte 2,
  and with one primary a program's r2 is its pa0. The animation's rate moves with the
  program cache though it runs none of the new programs: 206.9 frames a second with this
  program's first build, 198.8 with the last (one primary more).
- The integer instructions: `ima16` (a × b + c in two 16-bit lanes) with `libusc`'s
  `iadd16`, `isub16`, `imul16` and unsigned forms, and `imae` (a 16-bit half × a half + a
  half or 32 bits, 32 bits out), 116000 random ones the same as `libusc`'s. On the GPU, each
  measured on constants (lanes without carry, wrapping; zero- and sign-extension; signed
  products), then one pixel program from the colour (red and blue 255 − each by `isubu16`,
  green 3 × (green >> 2) by `imul16`, joined by a 32-bit `imae`): 489980 of 489980 pixels
  right, worst error 1. The animation: 206.5 frames a second one at a time.
- The VDM reads past the end of its control stream: a stream with 84 bytes left in its page,
  the next page unmapped, took a BIF fault at that page (the VDM, requestor 8), and every
  kick after it was Busy. With 980 bytes left, none. Every stream now has 512 bytes mapped
  after it, tested at the end of a page: no fault, all 45 scene checks pixel exact. The
  fault seen with 64 pixel programs in the cache was at the page after the copy's stream;
  64 programs alone run clean.
- The packs: all 54 of `vpck<d><s>` (U8, S8, O8, U16, S16, F16, F32, C10; libusc's
  `EncodeVecPackInstruction` gives which lanes each pair may write): of 108000 random ones,
  76656 the same as `libusc`'s, the rest rejected by both. On the GPU, 31 probes (a pixel
  program of constants each, 16 to a scene, pa0 read back at one pixel) in one run: float to
  integer rounds to the nearest, ties to even, and saturates; F16 lane x is the low half; C10 is a signed 10-bit lane, 1.0 = 0xff (0x200
  reads back as −2.0 exactly). All 45 scene checks of the run still pixel exact.
- The compiler's code, smaller: values shared, constants folded (add, mul, min, max) and read
  from the hardware's table (`cN`: pair N, lanes x, y; z, w read 0; `mov cN` pair N's first;
  read out of `libusc` with Ghidra, then measured), copies coalesced by the allocator, dead
  code dropped, z and w of a temporary read in place where the instruction reads four
  registers (the two-source instructions' first source; `vmad` reads z, w as 0, measured).
  22 hand probes of these facts and 15 compiled ones: 105 of 105 right, 45 scene checks
  pixel exact, the animation as before (206.2 frames a second, 222.2 two in flight).
- The compiler's `select` (and `less`): `vadd.t<cond> _, p0, a, -b`, the else value, then
  `p0 mov` of the then value over it (a predicated write keeps the register live: the
  allocator reads it too). Each of the six conditions with a − b = −1, 0 and 1, a pair
  selected, a constant compared: 8 compiled probes, 113 of 113 right, 45 scene checks
  pixel exact.
- The compiler's blocks (`begin_if`, `end_if`): the test, the else value, `!p0 br` over the
  block, its then value; the offset set once the program is laid out. A block's values stay
  in it (shared values and copied constants too). Two blocks in a probe (one run, one
  skipped, a constant loaded in the skipped one used after), `c0` in a test, and the six
  predicate scenes' branch programs compiled: 115 of 115 probes, 45 scene checks pixel exact.
  The animation's rate moved with where the programs sit (197.9 to 205.9 frames a second).
- The compiler's text front end (`exynos_5410_usc::parse`): `let c = mad(pa0: vec4, sa0:
  vec4, sa4: vec4); pa0 = pack(c);`. The colour and modulate programs on the GPU come from
  it (the same words as built in Rust).
- The compiler's blocks in blocks, else blocks and unrolled loops (`for i in 0..4 { s = s *
  2.0 + i; }`: four `vmad`s). Measured for it: `vdp` sums four lanes (and multiplies what
  follows a pair by 0: an infinity there gives NaN), the second source of the two-source
  instructions reads a pair, `vmul` rounds ties up, `vadd` to even, `vmad` the product then
  the sum (not fused). Constant folding and a product read once by a sum turned into `vmad`
  follow that. 131 of 131 probes, 45 scene checks pixel exact (the animation 198.6 frames a
  second, as the programs' places moved).
- The compiler's loops that branch back (`begin_loop`/`begin_while`, `end_loop`; text `while
  x < 100.0 { … }`, `for i in 0..n`, `for` beyond 64 turns): the values carried round each
  have a register, the next turn's computed in it where nothing reads it between, else
  copied at the end in an order that reads before it writes (a cycle through one copy aside);
  `p0 br #-n` back. A register live into a loop lives to its branch back. Nine probes (100
  turns, a while that runs none, a loop in a loop, carried values in order and trading
  places, a vec2, a computed bound, a block in a loop): 140 of 140. The predicate scenes'
  branch programs now count with a loop whose turns differ from pixel to pixel (1 to 16,
  16 × red taken down by 1, against ceil worked out without it, 4 off the test where wrong):
  45 scene checks pixel exact, so a predicated branch back is taken pixel by pixel too (the
  scene renders in 7.5 ms, not 6.5). A negated hardware constant (`-c1`) read as its negation.
- The compiler's single floats two to a register pair: one at an odd register is written by
  a vector instruction's lane y (its sources' lane y reading what lane x did) and read as
  `r0.yyyy`, a complex instruction's source as `r0.y`. Allowed where each instruction on it
  encodes so; the program kept with or without, the fewer instructions then temporaries.
  142 of 142 probes (the loops with four carried values in 5 and 7 temporaries, not 9; the
  select probes in 4, not 7), the predicate scenes' loop programs in 3: 45 scene checks pixel
  exact.
- The compiler's constants loaded before loops: what a loop's body (or a block or loop in it)
  loads by `limm` is loaded once before the outermost loop, the same instructions but fewer
  run (a block in a loop: 10.0 and −3.0 no longer loaded each turn). 142 of 142 probes, 45
  scene checks pixel exact.
- `vdp`'s arithmetic measured (11 probes): the products not rounded, the sum wider than a
  float but not exact, rounded once, ties up; `vdp3` leaves w out. The compiler's `dot` of
  three or four floats by it, in two dual-issue pairs (the first source into `i0` by
  `vmov4`, then `vdp4`; each pair's other operation a `frcp` whose result is unused): 2
  instructions where products and sums took 4, possibly differing from them in the last
  bit, always lowered the same way. 161 of 161 probes, 45 scene checks pixel exact.
- G3, perspective and culling ([gpu-render.md](docs/gpu-render.md#perspective-and-culling-g3)):
  a vertex program of our own (`VertexProgram`, `Mesh::vertex`), compiled from text on the
  host, takes a cube through a 4 × 4 matrix in its uniforms to clip space (w 3.6 to 6.4). The
  MTE divides by w, the iterators interpolate perspective correct: 141 485 of 141 485 cube
  pixels right with the depth test (worst channel error 1; linear on screen would be right in
  3250). MTE control bit 0 culls the triangles clockwise on screen, bit 1 the counterclockwise
  (`Cull`): each culled cube pixel exact against the faces kept. A render 6.5 ms.
- G3, vertex layouts of our own ([gpu-render.md](docs/gpu-render.md#vertex-layouts-of-our-own-g3)):
  `Layout` (words, a stride, up to 16 elements each DMAed to a register of its own), the PDS
  program and the DMS word as `libGLESv2` makes them for any number of elements and
  primaries (under the emulator). A lit cube: 24 vertices of 8 words (position, a word no
  element takes, normal, colour; the normal and colour to pa0, the position to pa4), lit in
  its vertex program (20 instructions): 149 796 of 149 796 pixels right (worst channel error
  1), none if it were unlit.
- G3, varyings and pixel programs of our own ([gpu-render.md](docs/gpu-render.md#varyings-and-pixel-programs-of-our-own-g3)):
  `PixelShader` (a compiled core, its varyings of 2 to 4 floats) and `OwnPixelProgram`
  (textures and uniforms a draw), linked as GLES2 links (texture coordinate selects 1, 3, 7;
  the PDS iteration program as `libGLESv2` makes it for 1 to 10 varyings). Measured: a
  varying of 3 floats is iterated into 4 registers, the fourth 1.0 (with 3 registers its third
  float is lost). A textured, lit cube with varyings of 3, 2 and 4 floats: 135 966 of 135 966
  pixels right (worst channel error 1).
- G3, clipping ([gpu-render.md](docs/gpu-render.md#clipping-g3)): the GPU clips by itself
  with the MTE state as set. A floor through the near and far planes (corners behind the
  eye), a cube cut open by the near plane and a triangle reaching thousands of pixels past
  the screen all match a GL clip-space clipping model pixel for pixel (worst channel error
  1 to 2); unclipped models miss by 80 227 and 50 551 pixels.
- G3, blending ([gpu-render.md](docs/gpu-render.md#blending-g3)): the blend is the pixel
  program's last instruction, a `sop2` of its result with the tile's colour, built as
  `libGLESv2` builds it, and the triangles translucent in ISP A. Eleven see-through layers
  over the cube, in nine blend modes and overlapping one another: 1 965 920 of 1 965 920
  pixels right against GL's blending (worst channel error 1, 99.92 % exact); drawn opaque,
  225 184 would be.
- G3, textures ([gpu-render.md](docs/gpu-render.md#textures-g3)): five texel formats
  (RGBA8888, BGRA8888, RGB565, ARGB1555, ARGB4444), the twiddled and strided layouts, repeat,
  mirrored repeat and clamp, bilinear filtering and mipmaps (nearest level and trilinear),
  each a rectangle whose pixel program writes the sampled word: 1 253 256 of 1 253 256 pixels
  exact against a model of the TAG (16-bit texels widened by repeating their high bits,
  weights in 64ths of a texel, levels blended in 64ths).
- G3, a small API and an application on it ([gpu-render.md](docs/gpu-render.md#a-small-api-and-an-application-on-it-g3)):
  `drivers::gpu` (`Gpu::start`, programs, vertex and index buffers kept in GPU memory,
  textures with their mip levels, a `Frame` of `Draw`s, a `Display` triple buffered with two
  frames in flight). `gpu_cube`: a lit cube with a trilinear tiled texture turning over a
  gradient background, 59.9 frames a second, 597 to 599 of every 600 flips one vertical sync
  apart, none late, none into the buffer on screen; 16 µs to build a frame. The frame checked
  on screen: the background's edge lines exact, the cube in the middle.
- Dual issue: two operations in one instruction through the internal registers `i0`..`i2`
  (`vdp4 r4, i0, -i1 + frcp i2, r0.x`; the 12 vector and 8 scalar operations of libusc's
  pair tables, the mode and source configuration picked from the operands): of 14000 random
  pairs, 8857 the same as `libusc`'s, the rest rejected by both. On the GPU, 23 probes: both
  operations read the internal registers as they were before the pair; they keep their
  values between instructions; a vector from the unified store is four F32 registers (two
  of halves with `.f16`); `frsq` and `flog` are 2 ulp off, the others exact. All 45 scene
  checks still pixel exact.
- The shader compiler (`exynos_5410_usc`), on the GPU: programs built in Rust and compiled on
  the host (`gpu_render_test`'s `build.rs`). The colour transform and the modulated texture
  drawn by compiled pixel programs instead of the hand-written ones: every scene check pixel
  exact (45 of 45). 14 compiled probes (a broadcast `vmad`, a subtraction by swapped
  sources, a dot product, a pack, unpack and scale, `normalize`, `rcp`/`rsq`/`log2`/`exp2`,
  fract and floor, clamp, mix, the integer ones, eight floats live with registers reused):
  85 of 85 probes right. Measured on the way: an instruction reads its sources before it
  writes, lanes crossed included (`vmul r0, r0.yxwz, r2`). The test's SVC stack, 16 KiB, was
  too small once the program cache kept 112 probes (the animation stalled at its second
  frame, the render never reported): 64 KiB now. The animation: 206.1 frames a second one at
  a time, 222.1 two in flight, 59.9 shown.

`g2d_test` (FIMG2D, `drivers::g2d`, programmed as the vendor kernel's `fimg2d4x_*`):

- SBOOT leaves `CLKGATE_IP_G2D` all open (0xFFFFFFFF), `CLK_DIV_G2D` 0x12, and the engine's
  System MMU (0x10A60000) off (`CTRL` 0, version 0x80000001): the engine reads and writes
  physical addresses. After the reset `ROP4` is 0xCCCC (source copy) and `ALPHA` 0xFF.
- 1080 × 1920 × 32 bits: a fill in 2.93 ms (2833 MB/s; 3.9 ms with the cache maintenance
  around it, against 44.7 ms for the CPU writing pixel by pixel), a copy in 3.28 ms
  (2530 MB/s each way; 4.8 ms with the caches, the CPU 83.5 ms). Bilinear 540 × 960 to full
  screen in 11.9 ms. Both writes set the unused top byte of XRGB8888 to 0xFF.
- Exact, every pixel: the fill, the copy, a 300 × 400 copy elsewhere with 8 pixels around it
  untouched; the four quarter turns and both flips (`Rot90` puts the source's left column on
  the top line); nearest scaling, 3 × up and 3 × down, samples the source under the
  destination pixel's centre; RGB565 widened by repeating the top bits.
- Blending, 256 × 256 each, exact against the kernel's rounding (`BLEND_ROUND_0`,
  `((a + 1) b) >> 8`): premultiplied ARGB source over, a copy at global alpha 128, a
  half-transparent solid colour over (65 536 of 65 536 each). Against `a b / 255` rounded,
  source over is off by 1 in 69 % of the pixels.
- The end of a blit by the engine's interrupt (SPI 91), the core asleep in `wfi` meanwhile:
  the same results and times (fill 2.93 ms, copy 3.27 ms), 1047 interrupts for 1047 blits,
  none unhandled or spurious. 1000 fills of 16 × 16 in 20.1 ms: 20 µs each with the cache
  maintenance, 6 µs of it the engine's start to its interrupt.
- Command lists (`Batch`, the format of mainline's `exynos_drm_g2d.c`: a count, the
  register pairs, the next list's address right after them; one blit a list). 1000 fills of
  16 × 16 in one batch: recorded in 0.73 ms, run in 1.30 ms (1.09 ms of engine, about 1.1 µs
  a fill), 2.0 ms against 20.4 ms one at a time, every pixel right. One start runs at most
  256 linked lists (the count of lists done in `DMA_STATUS` is 8 bits; a chain of 1000
  stopped after 256), so a batch is started every 256 lists, an interrupt each. A link put at
  the end of the list's 1 KiB instead of right after its pairs is not followed: the run
  stops after the first list. A scene of 21 fills and blits (scaled, rotated, blended, a
  translucent colour, a clip window, a blit that reads what an earlier one in the batch
  wrote), 540 × 960: 518 400 of 518 400 pixels the same as drawn blit by blit; 3.3 ms
  batched against 4.2 ms.

`pmic_test`:

- SBOOT leaves HS-I2C1 at its reset values and its pins, GPA2(2-3), as GPIO outputs driven
  high: it does not use the controller. Set up as the vendor kernel does (function 3,
  pull-ups, 400 kHz from `aclk_66`, measured at 66.5 MHz from MPLL 532 MHz), the S2MPS11 answers
  at 0x66: ID 0x82, power-on source 0x08.
- The display's supplies, with SBOOT's display on: LDO25 (`vcc_1.8v_lcd`) on at 1.8 V, LDO28
  (`vcc_2.8v_lcd`) on at 3.0 V, LDO6/LDO7 (MIPI 1.0 V / 1.8 V) on with `PWREN`. The S2MPS11
  board file (`board-universal5410-pmic-sec.c`) maps them; the MAX77802 one does not apply.
- GPF1(6) (`GPIO_MIPI_18V_EN` in the board file) is an output driven low with the display on,
  so on this phone it does not gate the MIPI supply; panel reset GPJ1(0) is high (released).

## Open questions

- HBM (400 nit) is not offered: it needs more of the panel's calibration (`0xC8` at offset
  72). The calibration is read from SBOOT's panel; whether the ELVSS base reads the same after
  our own power-on is not checked.
