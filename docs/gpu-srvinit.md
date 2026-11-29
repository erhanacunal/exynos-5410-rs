# SGX544MP3: microkernel, init scripts and bring-up order

What the userspace init (`libsrv_init.so`) hands the kernel, and what the kernel does with it.

Read from the stock firmware's `vendor/lib/libsrv_init.so` (SGX544 revision 115, three cores)
with Ghidra. The blob carries full DWARF (types, enums, local names; source files `srvinit.c`,
`sgxinit.c`, `sgxscript.h`, `sgxinit_um.h`), so the names below are the vendor's own. The other
PowerVR blobs in `vendor/` (`libusc`, `libsrv_um`, `libglslcompiler`, `libIMGegl`,
`libGLESv2_POWERVR_SGX544_115`, `pvrsrvctl`) carry DWARF too.

`pvrsrvctl --start` calls `SrvInit`, which calls `SGXInit`. `SGXInit` allocates the GPU memory
the microkernel needs, copies the microkernel and its PDS programs into it, patches addresses
into them, builds register-write scripts, and passes all of it in one `SGX_CLIENT_INIT_INFO`
(3200 bytes) to the kernel with `SGXDevInitPart2`. The kernel (`sgxinit.c`, GPL, in the vendor
tree) runs the scripts when it powers the GPU up. On bare metal we do both halves.

## Blobs embedded in `libsrv_init.so`

| Symbol | Size | What |
|---|---|---|
| `pbuKernelProgram` | 0x12120 | master microkernel, USSE code, runs on core 0 |
| `pbSlaveuKernelProgram` | 0x2be0 | slave microkernel, cores 1 and 2 |
| `g_pui32PDSUKERNEL_INIT_PRIM1` / `_INIT_SEC` / `_INIT_PRIM2` | 0x18 / 0x38 / 0x18 | PDS programs that start the microkernel |
| `g_pui32PDSUKERNEL_EVENTS` | 0x134 | PDS program for EDM events (master) |
| `g_pui32PDSSLAVE_UKERNEL_EVENTS` | 0x44 | PDS program for events on the slaves |
| `g_pui32PDSUKERNEL_LB` | 0x9c | PDS loopback events |
| `pbUSEProgramVDMContextStore`, `g_pui32PDSVDMCONTEXT_STORE` | 0x120, 0x18 | context switch terminate |
| `pbUSEProgramTAStateRestore`, `g_pui32PDSTASTATERESTORE` | 0x78, 0x2c | MTE state restore |
| `pbUSEProgramTASARestore`, `g_pui32PDSTASARESTORE` | 0x10, 0xac | secondary attribute restore |
| `aui32ClipperBugVDMStream`, `aui32ClipperBugPDSProgram`, `pbuClipperBugUSEProgram` | 0x28, 0xf0, 0x140 | clear-clip hardware workaround |

The blobs are proprietary; extract them from the phone's own firmware, do not commit them:
`python -I tools/sgx_blobs.py <vendor/lib/libsrv_init.so>` writes each to `firmware/sgx/<symbol>.bin`
(ignored by git) with a `manifest.txt` of sizes and SHA-256s. It finds them by symbol and
refuses a build whose sizes differ from the table. From this phone's firmware
(`libsrv_init.so` 177168 bytes, SHA-256 `d1716283…602627d`): `pbuKernelProgram.bin`
`4c0decb7…7be417c6`. The PDS programs start with their data segment, left zero in the blob
and patched by `SGXInit` (`INIT_PRIM1`: 16 bytes of zeros, then the code `0x07000185`,
`0xaf000000`).

## Memory the microkernel needs

Heaps come from the kernel (`SGXGetInfoForSrvInit`: the page directory's physical address and
32 `PVRSRV_HEAP_INFO`s; heap IDs 2 kernel code, 3 kernel data, 4 pixel shader, 5 vertex
shader, 6 PDS pixel code/data; the bases are in the kernel's `sgxconfig.h`).

Kernel data heap:

| Buffer (`SGX_CLIENT_INIT_INFO` field) | Size | Align |
|---|---|---|
| kernel CCB (`psKernelCCBMemInfo`) | 0x2000 | 0x1000 |
| kernel CCB control | 8 | 0x1000 |
| CCB event kicker (its address goes to reg `0xac4`, `EUR_CR_EVENT_KICKER`) | 4 | 0x10 |
| TA/3D control (`SGXMK_TA3D_CTL`), zeroed | 0x1a4 | 0x20 |
| host control, zeroed | 0x8c | 0x20 |
| SGX misc info, zeroed | 0x5c | 0x20 |
| PTLA write-back | 4 | 0x20 |
| HW perf circular buffer | 0x1040c | 0x20 |
| TA / 3D signature buffers | 0x418 / 0x724 | 0x20 |
| clear-clip WA: VDM stream, index buffer (0..23), PDS, USE | 0x80, 0x60, 0x200, 0x200 | 0x80 |
| clear-clip WA, not EDM protected: parameters, DPM page table, TPC, PSG regions | 0x14000, 0x1000, 0x8000, 0xc000 | 0x100000, 0x1000 ×3 |

TA/3D control is filled in: `sMKSecAttr.sTA3DCtl`, `.sHostCtl`, `.sCCBCtl` = the device virtual
addresses of those buffers, `sMKState.ui32BlockedPriority = 2`, `ui32HWPerfFlags` (app hint,
0), `sKernelCCB`, `ui32KernelPDDevPAddr` = page directory, `sPTLAWriteBackDevVAddr`,
`sHWPerfCBDevVAddr`, `sTASigBufferDevVAddr`, `s3DSigBufferDevVAddr`; +0x148..+0x154 = the SA
restore PDS program +0x10, +0x14, +0x34, +0x30. The signature buffers start with a count and
the registers to sample: TA 4 × `0x900..0x90c`, 3D 7 × `0x910..0x924, 0x30c`.

All programs go to the kernel code heap.

## Microkernel entry points and patches

Offsets into `pbuKernelProgram` once copied. "LIMM" means `PatchLIMM`, which writes a 32-bit
value into a USSE load-immediate instruction (bits 0..20 in word 0; bits 21..25 to word 1
bits 4..8, bits 26..31 to word 1 bits 12..17).

| Offset | Use |
|---|---|
| +0x30 | EDM generic event handler (in the events PDS program) |
| +0x18f0 | init, primary 1 (PDS `INIT_PRIM1`); LIMM `0x01001000` |
| +0x1900 / +0x1908 | LIMM: INIT_SEC PDS address >> 4 / TA3D control address |
| +0x1940 / +0x1950 | LIMM `0x00800900` / INIT_PRIM2 PDS address >> 4 |
| +0x1980, +0x1990 | init secondary, primary 2 |
| +0x19b0 / +0x19c0 | LIMM: events PDS address & ~0xf / `6` |
| +0x1af8 / +0x1c20 | LIMM: clear-clip USE address & 0xff800000 / PSG region base |
| +0x2880 | where core 0's USE starts (reg `0x8ba0`) |
| +0x28a0 | `|= 0x223e` |
| +0x3be0, +0x6fa0, +0x8fa0, +0xd4b0 | TA, SPM, 3D, 2D event handlers |
| +0x3db0, +0x7070, +0x92f0, +0xd800 | the same for loopback events |
| +0xeaa0 / +0xeaa8 | LIMM: TA state restore PDS >> 4 / `0x12022207` |
| +0xec78 / +0xeca0 | LIMM `0x2200e105` / SA restore PDS >> 4 |
| +0xfff8 / +0x10010 | LIMM `0x02800900` / loopback PDS >> 4 |
| +0x10f98 / +0x10fa0 | LIMM: VDM context store PDS >> 4 `| 0x20000000` / `0x0a028201` |

Slave: `pbSlaveuKernelProgram + 0x70 |= ((slave + 0x40 - code heap base) & 0x7fffff) >> 3`;
cores 1 and 2 start at +0x70.

A USE execution address in a PDS program (`SetUSEExecutionAddress`): code base register index
in bits 0..3, `(addr - code heap base) >> 3` from bit 4, `| 0x08000000`.

## Register scripts

Ops (`SGX_INIT_OPERATION`): 1 write, 2 read, 3 print, 4 halt. Each command is
`{op, offset, value}`, 12 bytes. The master's registers are at `0x4000..0x7fff`, core *n*'s at
`0x8000 + n * 0x4000` (the debug script prints the same offsets at +0x4000 steps for three
cores).

**Part 1** (before the microkernel is loaded):

| Op | Reg | Value |
|---|---|---|
| W | 0x4000 `EUR_CR_MASTER_CORE` | cores enabled − 1 (2) |
| R | 0x4000 | |
| W | 0x4020 | 0x2aa |
| R | 0x4020 | |
| W | 0x4004 | 0x2a |

**Part 2** (after):

| Reg | Value |
|---|---|
| 0x130 `EUR_CR_EVENT_HOST_ENABLE` | 0x4000 |
| 0x110 `EUR_CR_EVENT_HOST_ENABLE2` | 0 |
| 0x13c, 0xa7c, 0xa80 | 0 |
| 0xa74 | 0x208200 (`ui32DefaultDMSCtrl`) |
| 0xabc | 0x40 |
| 0xab8 | 1 |
| 0x800 | 0x10 |
| 0x818 | 0 |
| 0x804 | 0xc00 |
| 0x814 | 0xffff |
| 0xa00 | 0x7c000 |
| 0xa0c..0xa30 `EUR_CR_USE_CODE_BASE_0..9` | (pixel shader heap + i × 8 MiB) >> 6 `| 0x04000000` |
| 0xa34..0xa40 `USE_CODE_BASE_10..13` | (vertex shader heap + i × 8 MiB) >> 6 |
| 0xa48 `USE_CODE_BASE_15` | kernel code heap >> 6 `| 0x0c000000` |
| 0xb30 | 0x100 |
| 0xac4 `EUR_CR_EVENT_KICKER` | CCB event kicker address |
| 0xa68 / 0xa6c / 0xa70 | slave events PDS address & ~0xf / 3 / 0x12001 |
| 0x8a68 / 0x8a6c / 0x8a70 | INIT_PRIM1 PDS address & ~0xf / 1 / 0x12001 |
| 0x8a58 | 0x2200c000 (`ui32EventPDSEnable`) |
| 0x4a58 | 0x0804300f (`ui32MasterEventPDSEnable`) |
| 0x4808 | 4 (app hint `MPPimShareReservePages`) |
| 0x4144 | 1000 (`MPSplitThreshold`), `| 0x10000` if `MPCoreAllocationMode` ≠ 0 |
| 0x414c | `MPCoreAllocationMode & 3` (0) |
| 0xcba0, 0x10ba0 | (slave + 0x70 − code heap) >> 3 |
| 0x8ba0 | (master + 0x2880 − code heap) >> 3 |
| 0xbb4 | 0 |

**Deinit**: write 0 to `0xa58, 0xa68, 0xa6c, 0xa70, 0xa48, 0x130, 0x110, 0x0, 0x4, 0x4004,
0x4020, 0x4000`.

**Debug prints** (registers worth reading when it hangs): master `0x412c, 0x4c08, 0x4024,
0x4360, 0x4c74, 0x4118, 0x4144, 0x473c, 0x4800, 0x4670, 0x4280, 0x4288, 0x4334, 0x433c..0x4348,
0x4000`; per core (+0x8000 + n × 0x4000) `0x4e4, 0xa74, 0xaa4, 0xaa8, 0xb08..0xb1c,
0xb80..0xb9c, 0xe84, 0xe88, 0xc74, 0x0, 0x8, 0x23c, 0xa68..0xa70, 0x624, 0x628, 0x630, 0x664,
0x700..0x72c, 0x288, 0x294, 0x33c..0x344, 0x734`.

Most of these offsets are not in the GPL `sgx544defs.h` / `sgxmpdefs.h` (the public headers are
cut down); only `CLKGATECTL`, `CLKGATECTL2`, `CLKGATESTATUS`, `MASTER_CORE`,
`EVENT_HOST_ENABLE(2)`, `EVENT_KICKER` and `USE_CODE_BASE_n` are named there.

## Other values in `SGX_CLIENT_INIT_INFO`

| Field | Value |
|---|---|
| `ui32ClientBuildOptions` | 0x2036a418 (must match the kernel's build options) |
| `sSGXStructSizes` | 0x130, 0xb8, 0x518, 0x468, 0x518, 0x124, 0x104, 0x3c, 0x5c, 0x49c, 0x74, 0x8c, 0xfc, 0x8c, 0x20 |
| `aui32HostKickAddr[11]` | 0x154, 0x13a, 0x11f, 0xee, 0xfd, 0x171, 0x2e1, 0x2a6, (not set), 0x2a7, (not set) |
| `sDevVAddrPDSExecBase` / `sDevVAddrUSEExecBase` | 0 / pixel shader heap base |
| `ui32NumUSETemporaryRegisters` / `ui32NumUSEAttributeRegisters` | 0x180 / 0x8c0 |
| `ui32CacheControl` | 6 |
| `ui32EVMConfig` | 2 |
| `ui32EDMTaskReg0` / `ui32EDMTaskReg1` | 0xb10 / 0xb1c |
| `ui32ClkGateCtl` / `ui32ClkGateCtl2` | 0x002aaaaa / 0x0a8a8aaa |
| `ui32ClkGateStatusReg` / mask | 0x8 / 0xfeffffff |
| `ui32MasterClkGateStatusReg` / mask | 0x4008 / (1 << cores) − 1 |
| `ui32MasterClkGateStatus2Reg` / mask | 0x4024 / 0x1f |

App hints read, with defaults: `CoresEnabled` 3, `HWPerfFlags` 0, `MPPimShareReservePages` 4,
`MPCoreAllocationMode` 0, `MPSplitThreshold` 1000.

## Bring-up order (the kernel side)

From the vendor kernel: `drivers/gpu/pvr/services4/srvkm/devices/sgx/` (`sgxinit.c`
`SGXInitialise`, `sgxreset.c` `SGXReset`, `sgxpower.c` `SGXPostPowerState`),
`services4/system/exynos5410/` (power, clocks, timing) and `arch/arm/mach-exynos/`
(`clock-exynos5410.c`, `pm_domains.c`). The build is `SGX544`, `SGX_CORE_REV=115`,
`SGX_FEATURE_MP`, 3 cores, `SGX_FEATURE_SYSTEM_CACHE`. The register values below were not
worked out by hand: the vendor headers were run through `arm-none-eabi-gcc` with the
Makefile's defines and the values read back from the output. With these defines the errata in
effect are only `FIX_HW_BRN_31780`, `33657` and `36513`; also `SGX_FEATURE_MULTI_EVENT_KICK`,
`_PTLA`, `_2D_HARDWARE`, `_MULTIPLE_MEM_CONTEXTS` (8 directory lists), no `_36BIT_MMU`.

Register banks: `SGX_MP_CORE_SELECT(reg, n) = reg + (n + 2) * 0x4000`, so core *n* is at
`0x8000 + n * 0x4000`; the master (hydra) registers are at `0x4000..0x7fff`. Offsets below
0x4000 are written without a core select (the BIF and clock gating registers in the reset).
The register window is 0x20000 bytes at `0x11800000`.

**0. Power and clocks** (`sec_gpu_pwr_clk_state_set(ON)`):

1. `vdd_g3d` is S2MPS11 BUCK4 (`board-universal5410-pmic-sec.c`), always on and on at boot;
   the driver's default is 925 mV at 350 MHz (`sec_control_pwr_clk.c`), at least 900 mV
   at 266 MHz on wake-up.
2. G3D power domain: write 0 to the PMU's `CMU_CLKSTOP_G3D_SYS_PWR_REG` (0x148c),
   `CMU_SYSCLK_G3D_SYS_PWR_REG` (0x14cc), `CMU_RESET_G3D_SYS_PWR_REG` (0x158c), then
   `G3D_CONFIGURATION` (PMU + 0x4080 on the 5410) = 7, poll `G3D_STATUS` (+0x4084) & 7 == 7.
   PMU at `0x10040000`.
3. Clocks (CMU at `0x10010000`): VPLL (`VPLL_CON0` 0x10140, set to 350 MHz at boot;
   `mout_vpll` = FOUT_VPLL, `CLKSRC_TOP2` bit 16 = 1);
   `mout_g3d` = VPLL (`CLKSRC_TOP0` bit 24 = 1); dividers `sclk_g3d_core` (`CLKDIV_TOP3`
   bits 0..2) and `sclk_g3d_hydra` (bits 3..5); `sclk_g3d_core_sub` / `_hydra_sub` take them
   instead of XTAL (`CLKSRC_TOP3` bits 28, 29 = 1); gates `CLKGATE_IP_G3D` (0x10930): bit 8
   core, bits 1, 4, 5, 6, 9, 10, 11, 12 hydra. Then wait at least 10 GPU clocks.

**1. Host control** (`SGXUpdateTimingInfo`; `SGXMKIF_HOST_CTL`, 0x8c bytes):
`ui32PowerStatus` (+0x4) = 0; `ui32uKernelTimerClock` (+0x18) = core clock / microkernel
timer = 333 000 000 / 1000 = 333 000; `ui32HWRecoverySampleRate` (+0x14) = 1000 / 100 = 10;
`ui32ActivePowManSampleRate` (+0x1c) = 1000 × 50 / 1000 + 1 = 51 with active power management,
0 without (for bare metal: 0, so the microkernel never asks to power down). The kernel CCB
(0x2000), its control (8) and the event kicker are zeroed first.

**2. Init script part 1** (above).

**3. Reset** (`SGXReset`, MP version; "sleep" is `SGXWaitClocks(100)`, 100 GPU clocks):

| Step | Reg | Value |
|---|---|---|
| soft reset BIF, IPF, DPM, VDM, SLC, PTLA, cores 0..3 (+ MCI on hardware recovery) | 0x4080 `MASTER_SOFT_RESET` | 0x5ff (0x7ff) |
| sleep | | |
| | 0x4c00 `MASTER_BIF_CTRL` | 0 |
| `USSE_INVAL_REQ0`, ARB page size 0xc | 0x4d00 `MASTER_SLC_CTRL` | 0x0004c000 |
| `BYP_CC` | 0x4d04 `MASTER_SLC_CTRL_BYPASS` | 0x04000000 |
| sleep | | |
| remove the resets | 0x4080 | 0 |
| sleep | | |
| clock gating (`SGXInitClocks`, values from userspace) | 0x0 `CLKGATECTL` / 0x4 `CLKGATECTL2` | 0x002aaaaa / 0x0a8a8aaa |
| sleep | | |
| BIF contexts: | 0xc00 `BIF_CTRL`, 0xc74 `BIF_BANK_SET`, 0xc78 `BIF_BANK0`, 0xc84 `BIF_DIR_LIST_BASE0`, 0xc38..0xc50 `BIF_DIR_LIST_BASE1..7` | 0 |
| EDM uses directory list 7 | 0xc78 `BIF_BANK0` | 7 |
| EDM page directory | 0xc50 (`DIR_LIST_BASE7`) | page directory physical address (`>> 0`: no 36-bit MMU) |

The `MASTER_BIF_MMU_CTRL` block is compiled out for this revision (no BRN 31278/31620/31671/
32085). `EUR_CR_POWER` (0x1c) is then written 0 (all pipes on).

**4.** Kernel CCB event kicker = 0; memory tiling ranges (`EUR_CR_BIF_TILE*`) for heaps with an
X tile stride, if any.

**5. Init script part 2** (above).

**6. Start the microkernel**: `HostCtl.ui32HostClock` (+0x34) = a microsecond timestamp,
`HostCtl.ui32InitStatus` (+0x0) = 0, write barrier, then `EVENT_KICK2` on core 0:
reg `0x8ac0` = 1 (`SGX_MP_CORE_SELECT(EUR_CR_EVENT_KICK2, 0)`, `NOW` bit).

**7. Wait** until `HostCtl.ui32InitStatus & 1` (`PVRSRV_USSE_EDM_INIT_COMPLETE`), up to
`MAX_HW_TIME_US`. On timeout the driver dumps the debug script's registers. After that the
CCB read and write offsets must be equal.

Before the first power-up the kernel sets `HostCtl.ui32PowerStatus |= 0x20`
(`PVRSRV_USSE_EDM_POWMAN_NO_WORK`); step 1 clears it again.

The microkernel's interrupt is `GPU_IRQ_NUMBER`; the event registers are `EVENT_STATUS`
0x12c / `STATUS2` 0x118, cleared through `EVENT_HOST_CLEAR` 0x134 / `CLEAR2` 0x114,
enabled by `EVENT_HOST_ENABLE` 0x130 (part 2 sets 0x4000 there); BIF faults in `BIF_INT_STAT`
0xc04 / `BIF_FAULT` 0xc08.

What bare metal still needs that is not in this document: the GPU MMU page tables (the kernel's
`mmu.c`: page directory, page tables, the heap layout in `sgxconfig.h`) so that the device
virtual addresses above resolve, and memory for all the buffers.

## The GPU's MMU

From `hwdefs/sgxmmu.h`, `devices/sgx/mmu.c`, `sgxconfig.h` (this build: 32-bit address
space, no BRN 31620, no 36-bit MMU, no general mapping heap, no tiling, per-context PB);
driver in `drivers::sgx_mmu`.

- Two levels, 4 KiB pages. Directory entry (1024, 4 MiB each): table address in bits 31:12,
  page size in 3:1 (0 = 4 KiB), valid bit 0. Table entry (1024): page address in 31:12,
  `EDMPROTECT` 0x10, `CACHECONSISTENT` 0x8, `READONLY` 0x4, `WRITEONLY` 0x2, valid 0x1.
- Device physical = CPU physical (`SysCpuPAddrToDevPAddr`). The GPU does not snoop the CPU's
  caches: clean the tables out, then `BIF_CTRL_INVAL` (0xc34) = 8 (all).
- The directory goes in `BIF_DIR_LIST_BASE0` (0xc84) / `BASE1..7` (0xc38..0xc50); the EDM
  uses list 7 (`BIF_BANK0` = 7). `BIF_CTRL` (0xc00) bits 9-19 make requestors bypass the MMU;
  SBOOT leaves 0xef600 there, the kernel's reset writes 0.
- Faults: `BIF_INT_STAT` (0xc04) requestors in 13:0, type in 18:16; `BIF_FAULT` (0xc08) page in
  31:12, SB in 8:4, directory list (CID) in 3:0. Measured: the EDM's PDS fetch is requestor
  bit 13; type 5 = no directory entry, type 1 = no table entry. `BIF_CTRL` bit 4 clears.

Heaps (`SGXBuildDeviceMemoryInfo`):

| Heap | Base | Size |
|---|---|---|
| 2D (not created with PTLA) | 0x00100000 | 0x07eff000 |
| General | 0x10000000 | 0xc1fff000 |
| Percontext 3DParameters | 0xd2000000 | 0x0ffff000 |
| TA Data | 0xe2000000 | 0x0cfff000 |
| CacheCoherent (sync objects) | 0xef000000 | 0x00fff000 |
| PDSPixelCodeData | 0xf0000000 | 0x01fff000 |
| Kernel Code (microkernel, its PDS programs) | 0xf2000000 | 0x0007f000 |
| PDSVertexCodeData | 0xf2400000 | 0x01bff000 |
| KernelData | 0xf4000000 | 0x04fff000 |
| PixelShaderUSSE (10 × 8 MiB code segments) | 0xf9000000 | 0x04fff000 |
| VertexShaderUSSE (4 × 8 MiB) | 0xfe000000 | 0x01fff000 |

The shared 3D parameters heap is empty (`SUPPORT_PERCONTEXT_PB`).

## On bare metal

`drivers::sgx_uk` does all of the above, measured on the phone (`gpu_uk_test`): the microkernel
reports `INIT_COMPLETE` 633 µs after the kick. Details that the tables above leave open:

- `SetUSEExecutionAddress(word, addr)`: `word | (((addr − code heap) >> 23) + 15) & 0xf |
  ((addr − code heap) << 1) & 0xfffff0` (code base register 15, `USE_CODE_BASE_15`, is the
  kernel code heap).
- PDS data segments as `SGXInit` writes them (word offsets in bytes; *U(x)* is the above with
  `word` 0, *U′* with `| 0x08000000`):
  - `INIT_PRIM1` +0 *U′(K + 0x18f0)*, +4 1, +8 0; `INIT_PRIM2` the same with *K + 0x1990*;
  - `INIT_SEC` +0 TA/3D control, +4 0x3f, +8 0, +0x10 *U(K + 0x1980)*, +0x14 1;
  - slave events +0 0, +4 0x100, +8 0, +0x10 TA/3D control, +0x14 0x200, +0x20
    `0x08000000 | U(S)`, +0x24 1;
  - events +0 0, +4 0x100, +8 *U′(K + 0xd4b0)*, +0xc *U′(K + 0x8fa0)*, +0x10 0x200, +0x18
    *U′(K + 0x3be0)*, +0x1c *U′(K + 0x6fa0)*, +0x20 1, +0x24 0, +0x28 *U′(K + 0x30)*;
  - loopback +0 0, +4 0x200, +8 0, +0xc 0x4000f, +0x10 *U′(K + 0x92f0)*, +0x14/+0x24/+0x34/
    +0x44 1, +0x18 0x120080, +0x1c 0x210000, +0x20 *U′(K + 0x3db0)*, +0x30 *U′(K + 0xd800)*,
    +0x40 *U′(K + 0x7070)*;
  - VDM context store +0 `U(0x01000000, use)`, +4 0, +8 0 (and its USE program's LIMM at
    +0x10 = TA/3D control + 0xdc); TA state restore +0 TA/3D control, +4 0, +8 0, +0x10
    *U(use)*, +0x14 1; SA restore +0 `U(0x05000000, use)`, +4 3, +8 0.
- TA/3D control (`SGXMK_TA3D_CTL`, 0x1a4): +0 itself, +4 host control, +8 CCB control,
  +0x14 `ui32BlockedPriority` 2, +0xa0 `ui32HWPerfFlags` 0, +0xb8 CCB, +0xbc page directory
  (physical), +0xc8 PTLA write-back, +0x148..+0x154 SA restore PDS +0x10/+0x14/+0x34/+0x30,
  +0x158 HW perf buffer, +0x15c / +0x160 signature buffers.
- Host control (`SGXMKIF_HOST_CTL`, this build): +0 `InitStatus`, +4 `PowerStatus`, +0x14
  `HWRecoverySampleRate` 10, +0x18 `uKernelTimerClock` (core clock / 1000), +0x1c
  `ActivePowManSampleRate` 0, +0x30 `TimeWraps`, +0x34 `HostClock`, +0x38 `AssertFail`.
- The clear-clip workaround's parameter memory, DPM page tables and TPC buffer are allocated
  by `SGXInit` but never referenced in the init; they are left out, and the init completes.
- Kernel CCB commands (`SGXScheduleCCBCommand`): 256 slots of `SGXMKIF_COMMAND` (32 bytes:
  `ui32ServiceAddress` = `aui32HostKickAddr[type]`, `ui32CacheControl`, `ui32Data[6]`); the
  write offset is CCB control +0, the read offset +4; after the command, the write offset
  and the event kicker are incremented (mod 256), then `EVENT_KICK` (0xac8) on core 0 = 1
  (`EVENT_KICK2` only with BRN 26620, not in this build). `GETMISCINFO` takes the
  `PVRSRV_SGX_MISCINFO_INFO` buffer in `ui32Data[1]` and sets its flags' bit 0 when the
  features are written (+4 core rev, +8 core ID, +0xc DDK version, +0x10 DDK build, +0x14 /
  +0x18 the build's core and revision, +0x1c build options). Measured: answered in 65 µs.
- Interrupts (`SGX_ISRHandler`): GIC ID 149. `EVENT_STATUS` (0x12c) & `EVENT_HOST_ENABLE`
  (0x130), read in the window below 0x4000; the SW event (bit 14) is cleared by writing
  `EVENT_HOST_CLEAR` (0x134) = SW event | master interrupt (bit 31), and `EVENT_HOST_CLEAR2`
  (0x114) = 0. Why: `HostCtl.ui32InterruptFlags` (+0x20: HWR 1, ACTIVE_POWER 2, IDLE 4);
  count `ui32InterruptCount` (+0x88). After `GETMISCINFO` the microkernel raises two, with
  IDLE set.
- Page flags: code `READONLY`; the microkernel's buffers `CACHECONSISTENT | EDMPROTECT`
  (`PVRSRV_MEM` 0x4f); the PTLA write-back and PSG regions without `EDMPROTECT` (0x0f).

## Next

- The blobs: done (`tools/sgx_blobs.py`).
- The microkernel starts on bare metal: see "On bare metal". Next, a command through the
  kernel CCB.
- G0 is done (`gpu_test`): measured, part 1 is not optional. SBOOT leaves 0x4004 at 0, the
  cores' clocks off, and any access to a core's bank stops the bus until part 1 has run.
  0x0..0x4000 broadcasts writes to all cores and must not be read.
- The GPU MMU and the heaps: done, see "The GPU's MMU" above.
- Disassemble the microkernel's USSE: the encoders in `libusc.so` (`Encode*Instruction`, one
  per opcode, with DWARF) give the bit layout.
