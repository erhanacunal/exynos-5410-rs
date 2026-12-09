# The GPS: Broadcom BCM47521

What the GT-I9500's GPS is, how the stock software talks to it, and how far this crate goes.
Sources: the vendor kernel (`sec_gps_bcm47521.c`, `gpio-exynos5410-3g-rev00.h`,
`ja3g_00_defconfig`), the stock `/system/etc/gps.xml` and `/system/bin/gpsd` (Broadcom's
`glgps`, 3.9 MB, ARM, read in Ghidra; addresses below are Ghidra's, the file offset +
0x10000), and the phone (`gps_test`).

## The line

UART1 (`ttySAC1`) on GPA0(4-7), function 2, with RTS/CTS; `GPS_PWR_EN` GPX1(0) (the chip's
nSTDBY), `GPS_HOST_WAKE` GPX0(6) (EINT6). `gpsd` opens the port raw, 8N1, `CLOCAL | CREAD`,
`CRTSCTS`, at `gps.xml`'s 921600 (`OpenTTY`, 0x47d4c), and waits `GpioDelayMs` (250 ms) after
changing the power pin. `drivers::gps` does the same.

## What runs where

`gpsd`'s sources, by the file names in its asserts: `gpsd/` (the Android HAL, `GlGpsdInterface`:
`Init` at 0x41900 reads `gps.xml` and makes the `GlEngine`), `glposeng/` (the position engine)
and `glmeaseng/` (the measurement engine: acquisition, tracking, correlation vectors, bit sync,
C/N0). Both engines run on the host: the chip is a front end with correlators and its own
firmware ("ESW"), driven by remote calls. A position needs all of `glmeaseng` and `glposeng`;
this crate has only the first step.

## Start-up (`glmesrd_asicinit.cpp`)

1. **BRI**, the boot ROM's interface, bytes sent raw (`drivers::gps::bri`). Commands start
   `FE` (or `FF`, when answered) `00 FD` and end `FC`; every answer is 10 bytes,
   `FE 00 FD cmd sub b0 b1 b2 b3 FC` (0x22c78c). `gpsd`'s order (its states
   `bri_wait4flowcontrol`, `bri_wait4version`, `bri_wait4patchload`, ...):
   - `Bri_SendAutobaud` (0x22b954): 16 bytes 0x80; the ROM takes the rate from them (on the
     phone: answered at 921600; asked again at 115200 afterwards, no answer).
   - `Bri_RequestHwVersion` (0x22ae4c): `FF 00 FD 00 00 FC`. Answer `FE 00 FD 00 00`, the
     version (4 bytes, little-endian), `FC`. The phone's: `FE 00 FD 00 00 05 00 02 30 FC`,
     **0x30020005**, in 23 us. `gpsd` takes 0x30020004/5, 0x30030005, 0x30110004/5,
     0x30230004/5 (0x22ba24 on); 0x30020005 may become 0x30100005 (0x22ba5e). The names it
     knows: 4752_B1-B3, 47521_A0-A1, 4753_A0-A2.
   - First, autobaud then `Bri_ProgramHwFlowControl` (0x22ab34):
     `FE 00 FD 21 00 01 33 0E 10 FC`, answered `cmd 21 sub 00` with the same `01 33 0E 10`;
     no answer in 300 ms: autobaud and again. (`Bri_ProgramSwFlowControl` instead, when
     configured, sets XON/XOFF characters; from then on bytes are escaped as in the packets
     below. Not used here.)
   - The version, as above (`cmd 00`).
   - `FF 00 FD 1F 95 FC`, answered `cmd 1F sub 95`, all zeros on the phone (a status: seen
     only in `gpsd`'s own traffic, below; `gps_test` doesn't send it and the chip doesn't
     mind).
   - The patch (`glmesrd_asicinit_patchloader.cpp`). The chip's name from the version
     (0x22daac): 0x30020004/5 is "4752_B2", but with the 47521 RF type `gpsd` uses 0x30100005,
     "47521_A0", whose patch then "jumps to ROM" (0x226c58): the first 5 segments of its table
     (Ghidra 0x3aff00, 16 bytes each: bank, address, data, size; 0x2b94d8):
     bank 0 0x6000 4086 B, bank 0 0x7000 4060 B, bank 0 0x7FEC 4 B, bank 1 0x8000 6956 B,
     bank 2 0x8000 31294 B (`esw_dev:47521_A0@215693`). `tools/gps_patch.py` writes them out
     of `gpsd`.
     - Bank (0x22b54c), at the start and when it changes: `FE 00 FD 61 16 bank 00 00 00 FC`,
       then `FF 00 FD 1F 94 FC`, answered `cmd 1F sub 94`, `b0` the bank.
     - Each segment in blocks of 0x1000 (one 4 bytes short if under 4 would be left). A block
       (0x22c0cc) in chunks of up to 255 words, `FE words FD 61 17 DE C0 addr_lo addr_hi`, the
       words, `FC`; a length not a multiple of 4 ends with its last 4 bytes again as one word
       at their address. Then `FE 00 FD 21 18 addr_lo addr_hi len_lo len_hi FC`, answered
       `cmd 2F sub 15`: `b0..b2` the sum of the block's bytes, `b3` its CRC-8 (as below,
       not swapped); a mismatch: the block again (0x22c41c).
   - `Bri_GetOutOfLegacy` (0x22aed8): `FE 00 FD 00 00 55 AA 00 FF FC`. No ESW image is loaded
     for this chip ("using ROM").

   On the phone (`gps_test`): flow control answered, version 0x30020005, the patch in 13
   blocks, every check right the first time, 697 ms; 30 ms after `GetOutOfLegacy` the chip
   sends its first frame (below), CRC right: seq 0, flags 0, payload
   `07 10 02 01 72 06 30 02 00 05` (the version at its end, big-endian).
2. **INIT_STAGE A** (`esw_wait4version`, 0x22af7c): the patched firmware sends its version
   unasked (`gpsd` asks for it after 500 ms without, and sends `GetOutOfLegacy` again from the
   third trial). The IFC version must be `'r'` (0x72), else "IFC Version from FW not
   supported". The phone's packet, `07 10 02 01 72 06 30 02 00 05`: IFC 0x72, radio 0x06 (by
   the order `gpsd` prints them, not yet checked in its decoder), ASIC 0x30020005, which `gpsd`
   then calls 0x30100005. Done: INIT_STAGE A passes.
3. **INIT_STAGE B**: the RF type and frequency plan (`gps.xml`: `GL_RF_47521_BRCM_EXT_LNA`,
   `FRQ_PLAN_26MHZ_2PPM_26MHZ_300PPB`), the high-speed clock.
4. **INIT_STAGE C**: heartbeat, RTC capture, NvRAM read.

## Packets (`glmesrd_packet_manager.cpp`)

After the BRI, everything is in frames (receive: 0x2b6030; send: 0x2b6510, 0x2b64c4,
0x2b6854; header: 0x2b5ca8):

    E0 00 | seq | flags | fields | payload | crc | E0 01

- Escapes inside: `E0 02` for 0xE0, `E0 03` for the XON character, `E0 04` for XOFF. A bare
  XON or XOFF is flow control, not data. `E0 00` anywhere starts a new frame.
- `seq`: the sender's sequence number, one more each packet; a gap is "Message Lost".
- `flags`, each bit a one-byte field after it, in this order: bit 0 reliable (its field the
  reliable sequence number, counted apart: the other end acks it), bit 1 the reliable
  sequence number acknowledged (the chip sends an empty packet with only this for each), bit 2 the last valid reliable sequence number (the other end
  saw a wrong one), bit 3 messages the chip lost, bit 4 garbage bytes the chip saw.
- `crc`: CRC-8, polynomial 0x4D, MSB first, initial 0 (table at 0x360b40; 0x20ed4c), over
  `seq` to the end of the payload as sent unescaped, sent with its nibbles swapped.
- A "reliable" layer above (`glmesrd_packet_manager_reliable.cpp`): resends until acked,
  "Comm Dead" after its trials. The payloads are RPCs (`glmesrd_transaction_rpc_*_sardine`).
- A payload holds one or more RPCs (`glmesrd_transaction_builder.cpp`, 0x20f688 / 0x20f5a0):
  `len_lo | class + len bits 8-9 in bits 6-7 + bit 10 in bit 5 | method | len bytes`. The
  arguments little-endian (`glutl_stream.cpp`, 0x2b422c), unless the stream says otherwise.
  The chip's first packet is class 16 method 2 (the version: IFC 'r', radio, ASIC). Classes
  seen from the host 0 to 6 (6: requests; 4: the biggest, configuration and tables), from
  the chip 16 to 20 (17.6 and 18.0 the most, per-channel reports by their look).

## Watching `gpsd` (`tools/gps_qemu.sh`, `gps_bridge.py`, `gps_log.py`)

The stock `gpsd` runs on a PC under `qemu-arm` (its own Android linker and libraries, out of
the stock `system.img`) and drives the phone's chip through `gps_test`'s bridge (key `B`: the
console's bytes to UART1 and back, `A5` an escape for power on / off and leaving; at 115200
baud the patch takes 4 s, inside `gpsd`'s timeouts). Every byte both ways is logged with its
time; `gps_log.py` decodes the log (BRI commands, packets, RPCs). `gps_qemu.sh` has the steps
and what its `gps.xml` changes: no SUPL / LBS / LTO download (no network), no sensors (they
need Android's binder: `ASSERT(queue.get())` in `sensors_ndk.cpp`), the control pipe on
(`$pglirm,req_pos_single,100` starts a single fix: `gpsd` gives it 30 s; others:
`req_pos`, `req_meas`, `factory`, `startup`, ...). `gpsd`'s logcat lands in the root's
`dev/log/`, its NMEA in `nmea.txt`.

The first run (2026-12-09, indoors): the whole start-up as `gpsd` does it, a 30 s single fix
attempt (`$PGLOR,2,NEW,SSFIX,0,TO,30`), no satellite, no fix; the line clean
(`$PGLOR,2,SIO,TxERR,0,RxERR,0,TxCNT,88,RxCNT,198`); the chip's power by `gpsd`'s count
32.6 mA. 1041 lines of decoded traffic to read: what the host sends in INIT_STAGE B / C and
the requests, what each report from the chip holds.
