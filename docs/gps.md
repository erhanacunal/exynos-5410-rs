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

1. **BRI**, the boot ROM's interface, bytes sent raw:
   - `Bri_SendAutobaud` (0x22b954): 16 bytes 0x80; the ROM takes the rate from them (on the
     phone: answered at 921600; asked again at 115200 afterwards, no answer).
   - `Bri_RequestHwVersion` (0x22ae4c): `FF 00 FD 00 00 FC`. Answer `FE 00 FD 00 00`, the
     version (4 bytes, little-endian), `FC`. The phone's: `FE 00 FD 00 00 05 00 02 30 FC`,
     **0x30020005**, in 23 us. `gpsd` takes 0x30020004/5, 0x30030005, 0x30110004/5,
     0x30230004/5 (0x22ba24 on); 0x30020005 may become 0x30100005 (0x22ba5e). The names it
     knows: 4752_B1-B3, 47521_A0-A1, 4753_A0-A2.
   - `Bri_ProgramHwFlowControl` / `Bri_ProgramSwFlowControl` (XON/XOFF characters), then
     bytes are escaped as in the packets below.
   - Patches (`glmesrd_asicinit_patchloader.cpp`: segments by chip, blocks to a bank and an
     address, each checked by a CRC the chip returns, `Bri_EswLoadBlockAndRequestCrc`), an ESW
     image (none: "using ROM"), `Bri_GetOutOfLegacy`.
2. **INIT_STAGE A**: the ASIC's version over the packets below (ASIC, IFC, radio).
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
- `flags`, each bit a one-byte field after it, in this order: bit 0 (not known), bit 1 the
  sequence number acknowledged, bit 2 the last valid reliable sequence number (the other end
  saw a wrong one), bit 3 messages the chip lost, bit 4 garbage bytes the chip saw.
- `crc`: CRC-8, polynomial 0x4D, MSB first, initial 0 (table at 0x360b40; 0x20ed4c), over
  `seq` to the end of the payload as sent unescaped, sent with its nibbles swapped.
- A "reliable" layer above (`glmesrd_packet_manager_reliable.cpp`): resends until acked,
  "Comm Dead" after its trials. The payloads are RPCs (`glmesrd_transaction_rpc_*_sardine`).
