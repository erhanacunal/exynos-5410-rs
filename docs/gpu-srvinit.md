# SGX544MP3: what the userspace init (`libsrv_init.so`) hands the kernel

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

The blobs are proprietary; extract them from the phone's own firmware, do not commit them.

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

## Next

- Extract the blobs above from the ELF to files (outside the repo) for G2.
- Read the kernel's `sgxinit.c` / `sgxreset.c` for the order: reset, part 1, load, part 2,
  and how it starts the microkernel and waits for it.
- Disassemble the microkernel's USSE: the encoders in `libusc.so` (`Encode*Instruction`, one
  per opcode, with DWARF) give the bit layout.
