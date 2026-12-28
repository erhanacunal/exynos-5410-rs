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

1. **WiFi (BCM4335).** SDIO 4-bit on DW MMC channel 1 (`board-universal5410-wlan.c`,
   `drivers/net/wireless/bcmdhd/`, `CONFIG_BCM4335`). Steps:
   - done: the SDIO host on channel 1 and the card, 4 bits at 12 MHz, the chip ID (4335 B0) and
     its cores (README, `wifi_test`);
   - done: 50 MHz high speed, the card clock from EPLL started at 400 MHz (README);
   - done: the firmware download to the Cortex-R4 and its start; the console reads (README);
   - done: the 4412 crate's frame and ioctl layer (SDPCM over function 2, BCDC): `ver`, the MAC
     (README). `cisdump` and `otpdump` are unsupported by this firmware (-23): the default
     `nvram_net.txt` stays, as with the stock kernel;
   - done: scan (`escan`), both bands (README);
   - done: join and WPA2-PSK, the handshake on the host, both bands (README); the network's
     name and passphrase from `firmware/wifi/network.txt`;
   - done: traffic both ways, a DHCP DISCOVER answered by an OFFER (README);
   - done: IP over smoltcp (`wifi_device`): the lease, ping both ways, a TCP client and a
     server (README);
   - later: the chip's host wake line (GPX2(0)) to read only when something waits, power saving,
     and throughput measured.
   - The firmware is Broadcom's and is not committed (`firmware/` is ignored). Its place on the
     phone is the eMMC's USERDATA partition, read as ext4 (the 4412 crate has a reader to port);
     until then it is loaded another way (built in from `firmware/wifi/`, or over UART).
2. **`uart_boot` over WiFi**: the HTTP upload API the 4412 crate's `uart_boot` has, so an app is
   sent over the network instead of the 115200-baud UART.
   - done: `POST /boot` (with `X-CRC32`), the UART protocol alongside, `tools/httpboot.py`,
     `make.ps1 send -Http`; measured: 49 KB in 13 ms, superframes split, 0 bad frames
     (run from RAM; next time BOOT is flashed, it is this `uart_boot`);
   - later, with the eMMC's filesystem: the 4412 crate's `/save` (an application that boots
     by itself), `/flash` and `/system/<NAME>` (the WiFi settings and firmware on USERDATA).
3. **eMMC, faster and as files.** Reads work (polled, FIFO); next:
   - the read rate (`emmc_test` key `t`), then the IDMAC (DMA) read path of the Exynos 4412
     sibling crate's driver, with cache maintenance around the buffer: done
     (`Mmc::read_blocks_dma`), 55 MiB/s against 12.6 polled, the same data;
   - done: `mmc::PartitionWriter` (writes by the IDMAC, only inside a partition named
     in `WRITABLE`, USERDATA alone, never before block 8192 or past the GPT's last usable
     block), `exynos_5410_ext4` (the user's `ext4_rs`), `ext4_test`. The rule, confirmed by the
     user: the superblock's magic and the label `exynos5410` mean ours, mounted; anything else is
     formatted, only with USERDATA at block 12009472, 18759680 blocks, the last partition, and
     only after the `F` key on the phone. USERDATA formatted (2.6 s), 8 MiB at 27 MiB/s written,
     31 read back; the second start finds it ours;
   - done: `uart_boot` reads `system/wififw.bin`, `wifinv.txt`, `wifi.txt` from USERDATA
     (falling back to the build's copies), `POST /system/<NAME>` saves them, `httpboot.py
     --system`; all three read back and WiFi joined with them, also by a `uart_boot` built with
     `UART_BOOT_BUILT_IN=0` (265 KB, no Broadcom file or network in it), the one to flash;
   - a filesystem to load data from: the 4412 crate has FAT and ext4 readers; which partition
     holds the other project's data: USERDATA, as ext4 (the user's choice).
     On the first run it is formatted as ext4 by this code (the user's decision; it erases
     Android's data there).
   - Still never write to the eMMC until the user agrees to it.
4. **Audio: the WM5102 codec.** The GT-I9500 has a Wolfson WM5102 ("Arizona",
   `CONFIG_SND_SOC_ADONISUNIV_WM5102`), controlled over SPI2 and clock master on AIF1, which
   connects to I2S0 of the audio subsystem; its master clock MCLK1 is the 24 MHz crystal on
   `CLKOUT` (`board-universal5410-audio-w.c`, `mach-exynos5-audio.c`,
   `sound/soc/samsung/adonisuniv_wm5102.c`, `sound/soc/codecs/wm5102.c`, `arizona.c`,
   `drivers/mfd/arizona-core.c`, `wm5102-tables.c`). Steps:
   - done: SPI2 and the codec's power-up, ID 0x5102 rev 2, register reads and writes
     (`drivers::{spi, wm5102}`, `audio_test`, README);
   - done: the codec's boot, MCLK1, FLL1, SYSCLK at 24.576 MHz and AIF1 clocking out 48 kHz
     I2S, LRCLK measured on GPZ(2) (`Wm5102::{boot, start_sysclk, set_aif1}`, `drivers::audss`,
     README): the revision's register patch (`wm5102_patch`: rev 0 takes
     `wm5102_reva_patch`, later ones `wm5102_revb_patch`; the `case 0` has no `break`, so
     every revision gets rev B's, as ours, rev 2, would anyway), the crystal out on `CLKOUT`
     (`PMU_DEBUG`), FLL1 from MCLK1 to `rate × 512` for SYSCLK, AIF1 as master, I2S, 16 bits;
   - done: I2S0 as slave, polled, and the speaker path (SPKOUTL, the codec's own class-D)
     (`drivers::{audss, i2s, wdt}`, README); I2S0 needs `CON_RSTCLR` before its FIFO works.
     Only the codec's tone generator was heard then, not I2S0's sine (see the next step);
     `UNDERCLOCKED_STS` is the ASRC's, which nothing uses;
   - done: the Audience ES325, which sits in the data lines between I2S0 and AIF1, booted
     with Android's firmware and set to pass through (`drivers::es325`; its 1.1 V supply is
     LDO23, off after SBOOT); then I2S0 fed by its IDMA from the audio subsystem's RAM, heard
     from the speaker, volume and mute while it plays, the headphones (HPOUT1) heard
     (`I2s::start_idma`, `Wm5102::{route_aif1, set_output, set_volume, set_mute}`, README).
     Open: on the headphones both channels reach both ears equally (the headset's ground
     return open): try another headset, find what grounds the jack under Android;
   - later: headset detection and its buttons, the microphones (AIF1 transmit), the ES325's
     own processing.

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
   Done: `drivers::g2d` (fill, blit with format conversion, the Porter-Duff operations, global
   alpha, scaling nearest and bilinear, rotation and flips, a clip window), `g2d_test`: every
   case pixel exact against a model, a full-screen fill in 2.9 ms and copy in 3.3 ms
   (README). Done: the end of a blit by its interrupt, waited for in `wfi` (README).
   Not yet: overlapping source and destination (the
   direction registers), masks, ROPs, colour keys, YCbCr.
   Done: the command list DMA (`Batch`): 1000 small fills in 2.0 ms instead of 20.4 (README).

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
  reachable from the Non-secure world. Done (`gpu_test`, `drivers::sgx`, README): 1.1.5, three cores; init
  script part 1 must come before any access to the cores.
- **G1 (weeks): look at real traffic.** Get the stock SYSTEM image (the user's choice where
  from), find `pvrsrvinit` and the microkernel in it, and the init scripts; on stock Android,
  dump compiled shaders. Decide from what is there whether G2 is worth it. A `system.img`
  (Android sparse format, 2.5 GB) is now in `E:\repo\galaxy_s4`; the phone's own SYSTEM
  partition (2764 MiB) can also be read with `drivers::mmc`. The blobs are in
  `E:\repo\galaxy_s4\vendor` and keep full DWARF; `libsrv_init.so` is read:
  [gpu-srvinit.md](gpu-srvinit.md) (microkernel, its patches, buffers, init scripts, and the
  kernel's bring-up order: power, clocks, reset, scripts, kick, wait).
- **G2 (months): first triangle.** Microkernel loaded, MMU page tables, one kick of a hand-built
  control stream with harvested shaders. Done so far: the MMU page tables (`drivers::sgx_mmu`), measured: the
  EDM's fetch walks them, faults where nothing is mapped and reads what is (README). The
  stock microkernel loaded and started (`drivers::sgx_uk`, `gpu_uk_test`): initialised in
  633 µs, and answering `GETMISCINFO` through the kernel CCB in 65 µs (README), its interrupts
  taken and cleared. A first render (`drivers::sgx_render`, `gpu_render_test`,
  [gpu-render.md](gpu-render.md)): a TA and a 3D kick of an empty scene whose background
  object copies a source surface to the framebuffer through the TAG and the PBE, measured
  pixel exact in 6 ms (README). The first triangle through the TA's primitive path (MTE
  state block and its copy, the clear's vertex program, a VDM primitive block), as
  `libGLESv2`'s `SendClearPrims` draws its clear: measured, every pixel inside drawn and
  every pixel outside untouched (README), flat colour. Gouraud shading and the viewport
  transform, measured within 1 per channel of the expected blend (README). The depth test
  and several triangles per kick, measured pixel exact against a reference rasteriser
  (README). A vertex program of our own (`drivers::usse`: `limm`, `mov`, `vmad`, checked
  against `libusc`), a 2D transform, and a pixel program of our own (float colour, `vmad`,
  `vpcku8f32`), measured pixel exact (README). A texture sampled by our own pixel program
  (`smp2d`, the TAG state in secondary attributes), measured (README). Many triangles in one
  primitive block (one state, 288 indices over 63 shared vertices, `Mesh`), measured pixel
  exact; the iterators sample at the pixel's corner (README). Uniforms as secondary attributes
  instead of immediates, loaded by a PDS DMA as GLES does (the pixel secondary program, a VDM
  secondary update for the vertex program): the same 16 scenes measured right (README). Texture
  coordinates as their own varying (GLES2's output and texture coordinate selects, an FPU
  iterator for TC0): measured (README). Depth kept across renders (a depth buffer through
  `ZLSCtl`, the Z load/store, render flag 0x80): measured, a far triangle hidden by the depth
  a render before stored; tiles no triangle reaches are left alone, as GLES leaves them
  (README). The colour and a texture together (two iterators, each DOUTI with its layer size;
  the texel unpacked by `vpckf32u8`): measured, pixel exact (README). A render a frame
  (`Memory::mark`/`release` for each frame's scene, `sgx_render::wait` asleep in `wfi` on the
  GPU's interrupt, `destroy_target`/`destroy_context` by `SGXMKIF_CMD_CLEANUP`): 240 frames of
  the turning grid at 183.7 frames a second, checked frames pixel exact, the context and
  target cleaned up and their memory handed back (README). A program cache (`Programs`,
  `Output`, `sgx_mem::Packed`): a frame built in 108 µs and 4 pages, 195.9 frames a second
  (README). No tearing: a back buffer, the window flipped at the vertical sync
  (`Window::set_buffer`, FIMD1's frame interrupt): every flip one vertical sync apart, 59.9
  frames a second, never a render into the buffer on screen (README). Two frames in flight
  (render details a render, `sgx_mem::Arena` a frame): 223.7 frames a second against 206.9
  unshown, 201.5 against 178.8 with the grid 16 times; shown triple buffered at 59.9 (README).
- **G3: a usable 3D path.** G2 succeeded. What a 3D application needs on top of it, in steps,
  each measured against a reference on the phone (`gpu_render_test`):
  1. Done: perspective and culling. A vertex program of our own (`VertexProgram`,
     `Mesh::vertex`: a compiled core, its uniforms in the vertex secondaries), a 4 × 4 matrix
     to clip space: the MTE divides by w, the iterators are perspective correct, MTE control
     bit 0 culls the clockwise on screen, bit 1 the counterclockwise; the cube pixel exact
     (README, [gpu-render.md](gpu-render.md#perspective-and-culling-g3)).
  2. Done: vertex layouts of our own (`Layout`, `Element`: one interleaved stream, up to 16
     elements each to a register of its own; the PDS program and DMS word as `libGLESv2`
     makes them, under the emulator). A lit cube (normals, the light in the uniforms) pixel
     exact (README, [gpu-render.md](gpu-render.md#vertex-layouts-of-our-own-g3)). Several
     streams (the code is known) when something needs them.
  3. Done: varyings and pixel programs of our own (`PixelShader`, `OwnPixelProgram`: a
     compiled core, varyings of 2 to 4 floats linked as GLES2 links them, textures and
     uniforms a draw). A 3-float varying takes 4 registers (measured). A textured, lit cube
     pixel exact (README, [gpu-render.md](gpu-render.md#varyings-and-pixel-programs-of-our-own-g3)).
     Not yet: F16 varyings (the precision bit), several textures in one program on the GPU
     (the secondaries are laid out for them), the fixed kinds of `Programs` rewritten on top.
  4. Done: clipping. The GPU clips at the near and far planes (w < 0 included) and keeps
     triangles thousands of pixels off screen exact with the MTE state as set; three meshes
     match a GL clipping model pixel for pixel ([gpu-render.md](gpu-render.md#clipping-g3)).
     Not explored: user clip planes, the guard band registers.
  5. Done: blending. No blending unit: `libGLESv2` ends the pixel program with one `sop2`
     that blends its result with o0, the tile's colour, and marks the triangles translucent
     in ISP A (`Blend`, `PixelShader::blended`). Eleven layers over the cube (over, an alpha
     gradient, screen, add, multiply, subtract both ways, min, max, separate factors): 1 965 920
     of 1 965 920 pixels right against GL's blending, 99.92 % exact
     ([gpu-render.md](gpu-render.md#blending-g3)). Not yet: the constant colour's factors
     (`SOPWM`s), the colour mask's code, a framebuffer with alpha.
  6. Done: textures (`Texture`, `TexelFormat`, `TexelLayout`, `Filter`, `Wrap`: the TAG words
     as `libGLESv2` sets them up; `twiddled`, `level_offset`). RGBA8888, BGRA8888, RGB565,
     ARGB1555, ARGB4444, twiddled (square and not) and strided, the three wrap modes, bilinear,
     mipmaps by the nearest level and trilinear: 1 253 256 of 1 253 256 pixels exact against
     a model of the TAG's filtering (weights in 64ths). A sample of a mipmapped texture must
     run for every instance (`.skipinv` hangs the render), so the compiler drops `.skipinv` up
     to the last sample ([gpu-render.md](gpu-render.md#textures-g3)). Not yet: the compressed
     formats (PVRTC), cube maps, float and luminance formats, the LOD bias and clamps.
  7. Done: a small API (`drivers::gpu`: `Gpu`, `Program`, vertex and index buffers in GPU
     memory once, `Gpu::texture` with its mip levels, `Frame` of `Draw`s, `Display` triple
     buffered with two frames in flight) and an application of its own on it (`gpu_cube`): a
     turning lit, textured cube at 59.9 frames a second, flips one vertical sync apart, a frame
     built in 16 µs ([gpu-render.md](gpu-render.md#a-small-api-and-an-application-on-it-g3)).
     Not yet: a depth buffer across frames, several render targets (render to texture), the
     uniforms of several draws in one burst.
  8. Next: to be planned.

**Our own shader compiler**, in steps, each usable on its own:

1. done: the assembler and the differential tester (`exynos_5410_usse`, `tools/usse`,
   [usse.md](usse.md)): text to words for 22 instructions, every encoding checked against
   `libusc`'s assembler over random instructions (120000, no difference); the GPU programs
   assembled from text.
   Done: the texture samples' bias, replace and gradient forms, their result and coordinate
   formats, data and info together (31 instructions, 100000 more random ones agreed).
   Done: `wdf`, and a texture sampled by our own pixel program on the GPU (the TAG state in
   secondary attributes); `.end` corrected to the bit the GPU ends on.
2. Done: the vector instructions' test, writing a predicate (`vadd.tlt _, p0, r2, -r4`, the
   conditions of libusc's `setp`; `setp` itself is no instruction of this core), 100 000 more
   random ones agreed. On the GPU: a pixel program with a test into p0 and a predicated
   `limm`, each of the six conditions pixel exact (README).
   Done: branches and labels (`br`, `ba`, `name:`, resolved by `assemble`), 100 000 more
   random ones agreed; on the GPU, a branch on a test's predicate in a pixel program, each of
   the six conditions pixel exact (README).
   Done: the bitwise instructions (`and or xor shl shr asr rol`, `~` on the second source,
   immediates of 16 bits rotated), 134 000 random ones agreed; on the GPU, all seven in one
   pixel program, pixel exact (README).
   Done: the integer multiply-adds `ima16` (two 16-bit lanes; libusc's shorthands `iadd16`,
   `isub16`, `imul16` and their unsigned forms) and `imae` (16 × 16 + a half or 32 bits, 32
   bits out), 116 000 random ones agreed; on the GPU, each measured with constants, and one
   pixel program from the colour, pixel exact (README). Carry in/out and the byte formats not
   yet.
   Done: the packs, all 54 format pairs of `vpck` (libusc's older `PCK`/`UNPCK` are for cores
   without the vector unit): of 108 000 random ones, 76 656 the same as libusc's, the rest
   rejected by both; on the GPU, 31 probes of constants (`gpu_render_test`'s `probes.rs`, a
   pixel program each, read back at one pixel): rounding, saturation, the scaled ranges, F16
   halves, C10 measured (README).
   Done: dual issue, `first + second` on one line through the internal registers `i0`..`i2`
   (the oracle links the second as the first's `psNext`): of 14 000 random pairs, 8857 the
   same as libusc's, the rest rejected by both; on the GPU, 23 probes: a pair reads the
   internal registers as they were before it, `frsq` and `flog` a few ulp off (README).
   Done: the disassembler (`decode`, `disassemble`, `usse dis`): each family's fields read
   back by the same tables, kept only if they encode to the same words; listings with labels
   that assemble back; in `usse diff` every accepted instruction decoded back too, 200 000
   random ones, none astray ([usse.md](usse.md), "The disassembler").
   Done: the stock programs' fields. `phasimm` (the phase with the next one's address, rate
   and wait: libGLESv2's `phas`) and `vmov` (six formats), 5600 random ones agreed; `.words`
   for words without a text (the listing keeps them, so reassembles whole); `nearest`, the
   instruction a few bits off, for libGLESv2's hand-written words, whose extra bits are in
   fields the instruction does not use. Measured on the GPU: w1[21] of a repeated `mov`
   (libGLESv2's, not libusc's) repeats the same (probes 54–59). sgx_render's background
   vertex program now reads whole.
   Done: `vmovc`/`vmovcu8`, the move on a test (2300 random ones agreed).
   Done: the integer byte formats (`ima16`'s b and c, `.u8 .s8 .o8` with the byte `.lo` or
   `.hi`) and `imae`'s carry (`.cout`, `.cin`, `.i1`), agreed with libusc; measured on the
   GPU (probes 60–70, 71 of 71): `.lo`/`.hi` each lane's low or high byte, `.s8`
   sign-extended, `.o8` the byte − 128; the carry out of the 32-bit sum, back in as 1,
   through i0 or i1. The assembler now covers what the compiler below needs; the rest
   (`vmovc` on the GPU, `ima16`'s destination shift, flags-2 0x400) as it comes up.
3. The compiler (`exynos_5410_usc`), in steps:
   1. Done: the Rust builder and its lowering (`Builder`: inputs in place, float and integer
      operations, swizzles, `dot`/`normalize`/`mix`, textures, packs; straight-line code).
      Operands fitted by trying their forms on `exynos_5410_usse::encode` (commutative
      sources swapped, the rest copied to temporaries); per-component liveness, first-fit
      registers; an output written in place by its value's instructions when nothing reads
      those registers in between. On the host: `sgx_render`'s colour, texture and transform
      programs compile to the hand-written words; modulate to the same instructions in other
      temporaries.
   2. Done: on the phone. Compiled on the host by `gpu_render_test`'s `build.rs` (the
      compiler's tables do not fit the phone's stack); the colour transform's and the
      modulated texture's pixel programs replaced by compiled ones (`Programs::replace_core`),
      every scene pixel exact; 14 compiled probes right. An instruction reads its sources
      before it writes, lanes crossed included (measured). A vector source is four F32
      registers (probes 33, 34): the compiler could read z, w through a pair too, but reads
      pairs through x, y only.
   3. Done: smaller code. Values shared (the builder's), constants folded (add, mul, min,
      max: one IEEE operation each; not mad) and read from the hardware's table (docs/usse.md,
      "What the sources read"), a constant loaded once and only its lanes used; copies
      coalesced by the allocator (a copy from a placed value put onto it), a `vec`'s parts
      written in place with it; the order of a commutative instruction's sources with the
      fewest to copy; dead code dropped; z and w read in place where the instruction reads
      four registers. Measured: 105 of 105 probes, every scene pixel exact.
   4. Done: `select(cond, a, b, then, else)` and `less`, by a test into p0 and predicated
      moves; constants compared fold. Blocks: `begin_if`/`end_if`, a branch over the block
      where the test fails; the predicate scenes' branch programs compiled. Measured: 115 of
      115 probes, every scene pixel exact. The text front end (`parse`, `src/text.rs`): lets,
      inputs, outputs, operators, swizzles, calls, `select`, `if … { … } else …`; the colour
      and modulate programs `gpu_render_test` runs are written in it (the same words).
   5. Done: blocks in blocks, else blocks (`begin_else`; text `else { … }`, `else if`),
      loops unrolled in the text front end (`for i in 0..n`, assignments). Measured: `vdp`
      sums four lanes (not used: it multiplies whatever follows a pair by 0, NaN on an
      infinity); the second source reads a pair; `vmul` rounds ties up, `vadd` to even, and
      `vmad` rounds the product, then the sum. So folding takes a product only off a tie,
      folds `mad`, and a product read once by a sum becomes a `vmad`. 131 of 131 probes,
      every scene pixel exact.
   6. Done: loops with a branch back (`begin_loop`, `begin_while`, `end_loop`; text `while`,
      `for i in 0..n`, `for` beyond 64 turns): values carried round in registers (the next
      turn's computed in place where it can be, else copied as a parallel move), the live
      ranges into a loop to its branch back, a loop's constant compared loaded before it,
      negated hardware constants read as `-cN`. Measured: 140 of 140 probes, the branch scenes
      with a loop of 1 to 16 turns pixel by pixel, 45 scene checks pixel exact.
   7. Done: a single float in one register: the allocator may put it at an odd number (a
      pair's second register, written by lane y, read as `.y`) where every instruction on it
      encodes so; each program compiled with and without, the fewer instructions then
      temporaries. Measured: 142 of 142 probes (18 with 1 to 3 fewer temporaries, the
      four-carried-value loops that needed 9 now in 5 and 7), the branch cores in 3 not 5,
      45 scene checks pixel exact.
   8. Done: constants a loop loads (in blocks and loops in it too) loaded once before the
      outermost loop, found by lowering once and lowering again (the plain program kept if
      that runs out of temporaries). Measured: 142 of 142 probes, 45 scene checks.
   9. Done: `dot` of three or four floats by `vdp3`/`vdp4` in two dual-issue pairs (`vmov4
      i0, a + frcp d, i1`, then `vdp4 d, i0, b + frcp i1, i2`): 2 instructions, not 4.
      Measured first (11 probes): the products not rounded, the sum rounded once (ties up),
      so it may differ from products then sums in the last bit; always lowered so, the same
      expression gives the same bits in every program. A negated first source's sign put on
      the second, sources out of reach (an odd register) copied, once if the same. Measured:
      161 of 161 probes (8 new: three lanes, a sign, the rounding, a block, two dots, a loop,
      a normalize; the result at an odd register), 45 scene checks pixel exact. Two-lane dots
      stay products and a sum (`vdp`'s second source a pair: A's next registers would have
      to be finite).
  10. Next: to be planned.

## Open items, smaller

- `gpu_render_test` does not answer `r` (or anything on the UART) once it has printed its
  done line, even after a clean run (2026-11-30, four times): the phone has to be restarted
  by hand. Find where it waits (the key loop, the interrupts it left on).
  2026-12-01: with the test's SVC stack at 64 KiB (16 KiB overflowed), it answered `r` after
  each of seven runs: the overflow may have been the cause. Close it if it stays so.

- GPU render: the render itself (5 ms for 1080 x 1920) is now almost all of a frame. Where it
  goes (the background object's copy of the whole source, the three cores' split) is the
  next thing to measure before G3.

- The vibration motor's pulses wait in a busy loop, and each on or off costs about 2.5 ms of
  bit-banged I2C. For the UI: stop it from a timer interrupt instead, and keep `LSCNFG` cached
  so that switching it is two writes, not a read and two writes.
- Battery temperature: the thermistor is on the AP's ADC, channel 4 (`sec_bat_adc_ap_read`),
  converted with `temp_table` in `board-universal5410-battery.c`. Needed before charging
  faster, and for the gauge's `RCOMP` compensation (`max17048_rcomp_update`).
- Charging stays as SBOOT sets it (500 mA input, 466 mA charge): faster charging means writing
  the MAX77803's `CHG_CNFG_02`/`_09` by cable type, as `max77803_charger.c` does. Only with the
  temperature read, and when the user agrees to it.
- HBM (400 nit): needs the panel's calibration at `0xC8` offset 72 (`s6e8fa0` and `aid`).
- Whether the ELVSS base (`0xB6`, second byte) reads the same after our own panel power-on as
  after SBOOT's (measured only after SBOOT: 0x0A).
- Power and heat: idle the other cores (they are SBOOT's), gate the clocks SBOOT leaves on that
  nothing uses. The phone gets warm in long tests; the user powers it off between them.
  Done: the temperature sensors, the A15 clock from 200 MHz to SBOOT's 800, and a governor that
  throttles by temperature (`drivers::tmu`, `cpufreq`, `thermal`, `thermal_test`, README).
  Done: `vdd_arm` with the clock from the kernel's ASV table (`asv`,
  `cpufreq::enable_voltage_scaling`): group 3, 900 mV at every rate up to 800 against SBOOT's
  1.0 V, 1.3-1.5 °C cooler under full load (README). Below 800 MHz the table gives nothing
  more (900 mV is its floor), so the clock alone saves power there.
  Done: the A7 cluster's cores 1-3 started beside the A15s (`kfc`, `kfc_test`, README); its
  core 0 is held by the firmware for switching with A15 core 0.
  Done: A7 core 0 started by the kernel's switch hand-over (`kfc::probe_switch`): the
  `SMC_CMD_SAVE` before power-on and the GIC word cleared; eight cores.
  Done: the cluster switch of core 0 (`switcher`, `kfc_test` `X`, README): A15 to A7 in
  3.1 ms, back in 8.7 ms, the old core off, data intact, ten times in a row.
  Next for the switch: interrupts across it (the SPIs are moved, untested: the MCT tick
  before and after), all four cores switching together as the kernel does, the idle
  cluster's common block and PLL off after a switch (`exynos_cluster_power_control(.., 0)`,
  APLL's mux to the crystal first), `cpufreq`/`kfcfreq` following the cluster, and a
  governor that switches by load.
  Done: the A7s' clock (KPLL) and `vdd_kfc` from `kfc_asv_volt_info` (`kfcfreq`, `kfc_test`,
  README): 200-1200 MHz, each confirmed by the running cores; 950 mV at SBOOT's 600 MHz
  against its 1.0 V. Their cost by rate (`kfc_test` `e`, README): by battery sag, energy per
  cycle flat to 800 MHz, then 1.38 times at 1000 and 1.73 at 1200 (V²); +3 °C at most after
  30 s at 1200 MHz. In milliwatts only with a known current to calibrate the sag against.
  Not yet: A15 rates above 800 MHz (now possible: the ASV table has their voltages, raised
  before the clock), the A7s
  with caches (the CCI's snoops, or cache maintenance at each hand-over), the TMU's interrupts instead of polling, the
  governor from a timer interrupt, the body bias: the kernel sets `BB_CON0` (PMU + 0x780) to
  `ABB_X080` for group 3 (`arm_asv_abb_info`); what SBOOT leaves there is not read yet.

- Suspend to RAM (`suspend`, `suspend_test`, README, 2026-12-05): the phone goes to sleep
  and nothing wakes it (power key, PMIC alarm, SoC RTC tick). 2026-12-28, with the monitor's
  code read: the way to its `wfi` and back works, the wake-up is lost after it, even with the
  `SYS_AFTR` column (only the cores off). Linux's idle way down (`Wake::idle`) does wake, from
  AFTR and from LPA, by the SoC RTC's tick, the PMIC's alarm and the power key,
  after up to 180 s; it saves about 12 times what a busy A15 adds at 200 MHz. `standby`
  waits in it with `Options::lpa` (5 of 5 by the tick, README). Next: the power key's
  wake-up there, its saving in real use; for the full sleep, the boot ROM read. Also `suspend_test`'s USERDATA write (`SAVE`), which hangs.

- Heap, Embassy, RTC, standby (done, README): next for them, async drivers (the UART's
  receive, EINT pins, I2C and the eMMC awaited on their interrupts, as the 4412 crate has),
  the RTC's alarm (ALARM0, now in `drivers::rtc`) to wake from standby, standby on the
  A7s (`switcher`) with the A15 cluster off, WiFi kept connected through standby in the
  firmware's power save instead of off (its host-wake line), cores
  powered off instead of parked. Done: the touch screen and keys, WiFi held in reset and
  cores 1-3 parked, all inside `standby::enter` (README); WiFi measured with the chip running
  and joined again after (`wifi::join`, README).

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
- Vibration motor: MAX77803 haptic on its bit-banged bus, PWM timer 0, LDO14 (`vibe_test`).
  The buzz on touch and keys in `input_test`.
- GPS line: the BCM47521 on UART1 (crystal clock, 921600 baud, flow control), its power and
  host wake pins (`drivers::gps`, `gps_test`); the boot ROM stage (version 0x30020005, the
  ROM patch from `gpsd`, out of the ROM), the patched firmware's first packet decoded; the
  packets' link and RPCs, `gpsd`'s start-up replayed, a cold search of every GPS and GLONASS
  satellite by our own code (`drivers::gps::{link, search}`). The reports while tracking and
  a fix not done (`gps.md`).
- Battery and charger, read only: MAX17048 fuel gauge (voltage, state of charge, rate) and the
  MAX77803 charger's status, cable in and out (`battery_test`).
- eMMC read, polled, through DW MMC channel 0 as SBOOT leaves it; the GPT; partitions compared
  with the dumps (`emmc_test`).
- Heap (`heap`, TLSF), Embassy (`embassy`: executors on every core, time on the MCT), the
  S2MPS11's RTC (`drivers::rtc`), standby on the power key (`standby`) (`async_test`,
  `standby_test`).
