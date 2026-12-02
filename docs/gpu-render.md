# SGX544MP3: a render (TA and 3D kick)

What the userspace driver builds so that the microkernel runs the tile accelerator (TA) and
then the 3D (ISP/TSP/USSE pixel) pass over a frame, and what bare metal has to build in its
place. The microkernel itself is loaded as in [gpu-srvinit.md](gpu-srvinit.md).

Sources: the stock `libsrv_um.so` (render contexts, render targets, the parameter buffer,
`SGXKickTA`) and `libGLESv2_POWERVR_SGX544_115.so` (what goes into a kick for a frame), read
with Ghidra; both carry full DWARF. The structure layouts below are printed from the DWARF by
`tools/dwarf_structs.py` (`python -I tools/dwarf_structs.py <lib.so> NAME --deep`); their
sizes match the `sSGXStructSizes` that `SGXInit` hands the kernel (CMDTA 0x518, CMDTA shared
0x468, 3D registers 0x104, HWPBDESC 0x3c, HWRENDERCONTEXT 0x5c, HWRENDERDETAILS 0x49c,
HWRTDATA 0x74, HWRTDATASET 0x8c).

## The path of a kick

1. The client writes an `SGXMKIF_CMDTA` (0x518 bytes, plus 8 per 3D register update,
   rounded up to 64) into the render context's own **TA CCB** (a circular buffer of
   commands in GPU memory, separate from the kernel CCB) and advances that CCB's write offset.
2. The kernel (`SGXDoKickKM`, `sgxkick.c`) fills the command's `sShared` part (sync objects,
   status values; at CMDTA + 0x50) and sets `sShared.ui32CtrlFlags |=
   SGXMKIF_CMDTA_CTRLFLAGS_READY` (1).
3. The kernel puts an `SGXMKIF_CMD_TA` command in the kernel CCB: `ui32Data[1]` = the device
   virtual address of the `SGXMKIF_HWRENDERCONTEXT`; the rest of `ui32Data` is 0. The
   microkernel finds the TA CCB from the render context (`sTACCBBaseDevAddr`,
   `sTACCBCtlDevAddr`).
4. `bLastInScene` (bit 1 of the command's `ui32Flags`) means the scene is complete: after the
   TA, the 3D render of it follows.

## `SGXMKIF_CMDTA` as `SGXKickTA` fills it

| Offset | Field | Value |
|---|---|---|
| 0x000 | `ui32Size` | (0xa3 + number of 3D register updates) × 8, then rounded up to 64 |
| 0x004 | `ui32Flags` | see below |
| 0x008 | `aui32SpecObject[3]` | from the kick (`SGX_KICKTA_COMMON.aui32SpecObject`) |
| 0x014 | `ui32NumVertexPartitions` | (render context's vertex partitions, 3 if 0) << 26 |
| 0x018 | `ui32SPMNumVertexPartitions` | 0x0c000000 |
| 0x01c | `ui32RenderFlags` | see below |
| 0x020 | `ui32FrameNum` | the kick's frame number |
| 0x024 | `sHWPBDescDevVAddr` | the parameter buffer's `SGXMKIF_HWPBDESC` |
| 0x028 | `sHWPBDescUpdate` | 0 |
| 0x038 | `sHWRenderDetailsDevAddr` | the render details in use |
| 0x03c | `sHWDstSyncListDevAddr` | 0 without a destination sync list |
| 0x040 | `sHWRTDataSetDevAddr` | the RT data set |
| 0x044 | `sHWRTDataDevAddr` | RT data set + 0x18 + 0x74 × selected RT data |
| 0x048 | `ui32VisTestCount` | with visibility tests only |
| 0x04c | `ui32Num3DRegs` | 3D register updates appended at 0x510 |
| 0x050 | `sShared` | the kernel's (`SGXMKIF_CMDTA_SHARED`, 0x468) |
| 0x4b8 | `sTARegs.ui32TEAA` | 0x80000000 with 2 samples in X, 0x40000000 in Y |
| 0x4bc | `ui32TEMTile1` | `MTileNumber << 31 \| MTileX1 << 22 \| MTileX2 << 12 \| MTileX3` |
| 0x4c0 | `ui32TEMTile2` | `MTileY1 << 22 \| MTileY2 << 12 \| MTileY3` |
| 0x4c4 | `ui32TEScreen` | `ScreenXMax \| ScreenYMax << 12` |
| 0x4c8 | `ui32TEMTileStride` | `MTileStride` |
| 0x4cc | `ui32TEPSG` | 0x800000 (kick flags 0x200 or 0x800 without 1) or 0x400000 (with 1), else 0; `\| 0x80000` with the context's reg flag 2; `\| 0x2000000` with `ZLSCtl` bit 20 |
| 0x4d0 | `ui32VDMCtrlStreamBase` | the kick's `sTABufferCtlStreamBase` |
| 0x4d4 | `ui32MTECtrl` | the kick's `ui32MTECtrl` |
| 0x4d8 | `aui32TEPSGRgnBase[3]` | the selected RT data's region headers, one per core |
| 0x4e4 | `aui32TETPCBase[3]` | the RT data set's tail pointers, one per core |
| 0x4f0 | `ui32MTEWCompare` | 0x358637bd (1e-6 as a float) |
| 0x4f4 | `ui32MTEWClamp` | 0x358637bd |
| 0x4f8 | `ui32MTEScreen` | `(width − 1) \| (height − 1) << 12` |
| 0x4fc | `ui32USELDRedirect` | the kick's |
| 0x500 | `ui32USESTRange` | the kick's |
| 0x504 | `ui32BIFTAReqBase` | a parameter buffer base address `& 0xfff00000` |
| 0x508 | `ui32MTEFixedPoint` | 1 above 2048 pixels in either direction, else 0 |
| 0x50c | `ui32MTEMSCtrl` | the RT data set's `ui32MTEMultiSampleCtl` |
| 0x510 | `s3DRegUpdates[]` | {address in the HW render details, value} for each 3D register that changed since the last kick |

`ui32Flags`, from the kick's `ui32KickFlags` (*K*): bit 0 when the kick takes new render
details (*K* & 4, the start of a render); 0xc when *K* & 0x90 = 0x10, 4 if also *K* & 0x100;
2 when *K* & 0xa00 (the scene ends here: `bLastInScene`); 0x40, 0x20, 0x10, 0x80, 0x1000
from *K* bits 16, 17, 18, 25, 29; 0x400 from *K* bit 23. `bFirstKickOrResume` = flags & 5.

`ui32RenderFlags`: 0x80 (*K* bit 19), 0x100 (bit 20), 1 unless *K* & 2, 2 (*K* & 0x800), 8
(*K* & 0x3000), 0x10 unless *K* & 0x5008 = 8, 0x1000 (*K* & 0x400), 0x800 (bit 26); with
*K* & 0xa00 also 0x400 (0x404 with *K* & 0x8000) and the frame number << 14; with
visibility tests (*K* & 0x20) 0x20, and 0x40 unless *K* & 0x40; 0x200 with a TA/3D
dependency (*K* bit 24).

### The 3D registers (`SGXMKIF_HWRENDERDETAILS.s3DRegs`) at the start of a render

| Field | Value |
|---|---|
| `aui32VisRegBase[i]` | visibility test results + i × count × 4, or 0 |
| `ui32BIF3DReqBase` | the parameter buffer base `& 0xfff00000` (as `ui32BIFTAReqBase`) |
| `ui32BIFZLSReqBase` | the lowest of the depth/stencil load/store addresses, `& 0xfff00000` (the parameter base without them) |
| `ui32PixelBE` | the kick's `ui32PixelBE \| 0x80` |
| `ui32ISPIPFMisc` | `ui32ISPValidId \| ui32ISPIPFMisc` |
| `ui323DAAMode` | the RT data set's |
| `ui32ISPDBias` | the kick's |
| `ui324KRender` | 1 above 2048 pixels, else 0 |
| `aui32ISPRgnBase[3]` | the selected RT data's region headers |
| `ui32ISPRgn` | the size of core 0's region header buffer |
| `ui32ISPMTile` | `MTileStride` |
| `ui32ISPMTile1` / `2` | as `ui32TEMTile1` / `2` |
| `ui32DoublePixelPartitions`, `ui32ISPPerpendicular`, `ui32ISPCullValue`, `ui32ISPZLSCtl`, `ui32ISPBgObjDepth` | the kick's |
| `ui32ISPOGLMode` | the RT data set's flags & 1 |
| `aui32ZLSExtZRgnBase[3]` | the next RT data's core 0 region headers |
| `ui32ISPZLoadBase` etc. | each address − `ui32BIFZLSReqBase`, `& ~0xf` (`\| 1` for separate stencil) |
| `ui32ISPBgObj` | `ui32ISPSceneBGObj \| ui32ISPBGObj` |
| `ui32ISPBgObjTag` | the RT data's `ui32BGObjPtr1` |
| `ui32ISPMultisampleCtl`, `2` | the RT data set's |
| `ui32ISPTAGCtrl` | (2 if the context forces PT off, else 0) `\|` (threshold << 4, or 8 without one) |
| `ui32PDSPPState` | 1 without a triangle split threshold |
| `ui32TSPConfig` | 0x10 |
| `ui32EDMPixelPDSExec`, `Data`, `Info` | the kick's `ui32EDMPixelPDSAddr`, `DataSize`, `Info`: the pixel event (end of tile) PDS program |
| filters, CSC, TPU luma | the kick's |

`HWRenderDetails.ui32NumPixelPartitions` = context pixel partitions << 22, or 0x2000000.
The registers are copied into the HW render details (first 0x104 bytes) at the start of a
render; later kicks of the same render send only the changes, as `s3DRegUpdates`.

## Memory flags and heaps

`PVRSRV_MEM_*` (`include4/services.h`): READ 1, WRITE 2, CACHE_CONSISTENT 4, NO_SYNCOBJ 8,
EDM_PROTECT 0x40. The kernel's `mmu.c` turns CACHE_CONSISTENT into PTE bit 0x8 and
EDM_PROTECT into 0x10; no WRITE gives a read-only page. The values used below:

| Flags | Meaning | `sgx_mem` |
|---|---|---|
| 0x0b | read, write, no sync object: plain pages | `PLAIN` |
| 0x0f | and cache consistent | `CONSISTENT` |
| 0x4b | and EDM protect (only the microkernel writes) | `PROTECTED` |
| 0x4f | both | `KERNEL` |

Heaps (`ui32HeapID & 0xffffff`, `sgxapi_km.h`): 0 general (0x10000000), 1 TA data
(0xe2000000), 3 kernel data (0xf4000000), 8 sync info (0xef000000), 10 per-context 3D
parameters (0xd2000000, the parameter buffer). With heap 10 present the PB is per context,
and the kernel never touches it (`pb.c` serves only the shared PB).

## The render context (`SGXCreateRenderContext`)

In this order:

1. The per-context parameter buffer (below), of at least 0x40000 bytes (the `PBSize` app
   hint, in pages, overrides it).
2. The TA CCB (`CreateCCB(0x10000, 0x40, 0x688)`): kernel data heap, 0x4f, 0x10000 + 0x688
   bytes (the overrun area: a command never wraps), aligned 0x1000; its control, 8 bytes
   (+0 write offset, written by the host; +4 read offset, written by the microkernel), 0x4f,
   zeroed.
3. The TA/3D dependency sync object (heap 8, 4 bytes). Only kicks with flags 0x1800000 use
   it: bare metal goes without, and the microkernel accepts that.
4. VDM snapshot buffers, a master one and one per core: general heap, 0xb, 0x1f0 bytes; the
   MTE state flush buffer, 0x64 bytes; the secondary attribute save buffer,
   `((MaxSACount + 0x10) & ~0xf) × 4` = 0x840 bytes for 0x200.
5. The visibility test result buffer (heap 8, 0x4b, 32 × 4 bytes), only with visibility tests.
6. `SGXMKIF_HWRENDERCONTEXT` (0x5c bytes). The kernel allocates it (kernel data heap, 0x4f,
   aligned 32), copies the host's copy in, and writes the page directory's physical address
   at +0x08.

| Offset | Field | Value |
|---|---|---|
| 0x00 | `sCommon.ui32Flags` | 0x21 (1, and 0x20 for a per-context PB) |
| 0x04 | `sCommon.ui32Priority` | 1 |
| 0x08 | `sCommon.ui32PDDevPAddr` | the page directory's physical address |
| 0x0c | `sTACCBBaseDevAddr` | the TA CCB |
| 0x10 | `sTACCBCtlDevAddr` | its control |
| 0x14 | `ui32TACount` | 0 |
| 0x18 | `sHWPBDescDevVAddr` | the HW PB descriptor |
| 0x1c | `sMasterVDMSnapShotBufferDevAddr` | master snapshot >> 4 |
| 0x20, 0x24, 0x28 | `sVDMSnapShotBufferDevAddr[3]` | each core's snapshot >> 4 |
| 0x2c | `sMTEStateFlushDevAddr` | MTE flush buffer `& ~0xf` |
| 0x30 | `sSABufferDevAddr` | SA buffer |
| 0x34 | `ui32SABufferStride` | SA buffer size / 3 (0x2c0) |
| 0x38–0x54 | render lists | 0: the microkernel's |
| 0x58 | `ui32PID` | any (diagnostic) |

Nothing registers the context with the microkernel: it learns it from each TA command. To
destroy it: `SGXMKIF_CMD_CLEANUP` with `ui32Data[0]` = 2 (`PVRSRV_CLEANUPCMD_RC`; 1 for an
RT data set, 5 for a PB), `ui32Data[1]` = its address, then wait for
`HostCtl.ui32CleanupStatus` bit 0.

### The per-context parameter buffer (`CreatePerContextPB`)

1. `SGXMKIF_HWPBDESC` (0x3c): kernel data heap, 0xf, aligned 0x20, zeroed.
2. `SGXMKIF_HWPBBLOCK` (0x10): kernel data heap, 0xf.
3. The parameter memory: PB heap, 0xb, size + 0x22000, aligned 0x1000. *N* = its pages;
   Head = its first page's index from the heap base, Tail = Head + *N* − 1. Block: +0 *N*,
   +4 Head (16 bits), +6 Tail, +8 the descriptor, +0xc 0 (next block). Descriptor +0x38: the
   block.
4. The EVM page table, the DPM's free list: PB heap, 0xb, 0x40000 bytes (a word for each page
   of the 256 MiB heap). Entry[page] = next | prev << 16, a doubly linked list from Head to
   Tail; the first prev and the last next are 0xffff. Only Head..Tail are written.
5. Descriptor: +0x04 *N*; +0x08 and +0x18 the free list's head and tail (Tail << 16 | Head);
   +0x0c and +0x1c (Tail − 1) << 16; +0x10 the EVM table; +0x28 TA threshold *N* + 0x10;
   +0x2c, +0x30 ZLS and global thresholds (*N* − 0x22) & 0xfffff; +0x34 PDS threshold, the
   smaller of those two less 0x100, or 0. +0x14 (pages allocated) and +0x20, +0x24 are the
   microkernel's.

For 0x40000 bytes: *N* = 0x62, head and tail 0x00610000, prev 0x00600000, thresholds 0x72,
0x40, 0x40, 0.

### The TA CCB in use

There is room when `(size − 1 + read − write) & (size − 1)` exceeds the command. The client
writes the command at the write offset and advances it (`(write + rounded size) & (size −
1)`); the kernel then fills `sShared` and sets `READY` last, and only then sends the kernel
CCB command. So the microkernel goes by `READY`, not by the write offset. Bare metal does
the same with no kernel in between: the whole command, `READY` last, a barrier, the write
offset, the RT data set's pending count + 1, the kernel CCB command.

## The render target (`SGXAddRenderTarget`, `SetupRTDataSet`)

`ui32RendersPerFrame` 1 gives 2 RT data, taken in turn. Tiles are 32 × 32 pixels. Macro
tiles in mode 0 (always, unless the `MTModePixelThreshold` app hint is set): 2 × 2 of
*X2* × *Y2* tiles, *X2* = (tiles across + 1) >> 1 rounded up to 4 (to 2 with 2× MSAA),
*Y2* likewise; *X1* = *X3* = *X2*, *Y1* = *Y3* = *Y2*, `MTileNumber` 0; `MTileStride` =
*X2* × *Y2*. (Mode 1, 4 × 4 macro tiles: *X1* = (tiles + 3) >> 2 rounded, *X2* = 2*X1*,
*X3* = 3*X1*.) Below, *M* = macro tiles a side, *TX* × *TY* = tiles a macro tile, *W* =
*M* × *TX*.

Buffers once per RT data set:

| What | Heap | Flags | Size | Contents |
|---|---|---|---|---|
| render details, 3 sets (`SGXMKIF_HWRENDERDETAILS`; +0x104 = an 8-byte lock's address, the lock in heap 8) | kernel data | 0xf | 0x49c | zeroed |
| device sync lists, 3 (and a lock each) | kernel data | 0xf | 0x38 | zeroed; a kick may pass none |
| pending count | kernel data | 0x4f | 4 | 0; + 1 for each kick |
| `SGXMKIF_HWRTDATASET` | kernel data | 0x4f | 0x18 + 0x74 × RT data | below |
| tail pointers, one per core | TA data | 0xb | *P* × *P* × 8, *P* the power of two ≥ max(*W*, *M* × *TY*) | zeroed |
| context control, one per core | TA data | 0xb | 0x80 | zeroed |
| context OTPM, one per core | TA data | 0xb | 0x90, aligned 0x100 | zeroed |
| special object | PB heap | 0x4b | 0x200, aligned 0x1000 | below |
| DPM PIM table | PB heap | 0xb | 0x100 | zeroed |

and for each RT data:

| What | Heap | Flags | Size | Contents |
|---|---|---|---|---|
| region headers, one per core | TA data | 0xb | `(M × TY × W × 12 + 0x10b) & ~0xff` | not initialised: the TE writes them at the start of the TA (measured: 0x04000400, an empty region, and `TE_RGNHDR_INIT_COMPLETE` in `EVENT_STATUS2`) |
| context state | TA data | 0xb | 0x6e8 | zeroed |
| last region LUT | kernel data | 0x4f | *M* × *M* × 12 | below |

`SGXMKIF_HWRTDATASET`: +0 the pending count, +4 `ui32CompleteCount` 0 (the microkernel
counts renders here), +8 `ui32MTileWidth` *W*, +0x14 the number of RT data, and from +0x18
the RT data, 0x74 bytes each:

| Offset | Field | Value |
|---|---|---|
| 0x00 | `sHWRenderContextDevAddr` | the render context |
| 0x08 | `ui32LastMTIdx` | the last LUT index with bit 0 set |
| 0x0c | `ui16NumMTs` | 4 (mode 0), 16 (mode 1) |
| 0x10 | `ui32NumTileBlocksPerMT` | *TX* × *TY* >> 4 |
| 0x14 | `ui32MTRegionArraySize` | *TX* × *TY* × 12 + 12 |
| 0x18 | `sLastRgnLUTDevAddr` | the LUT |
| 0x1c | `sRegionArrayDevAddr[3]` | the region headers |
| 0x28 | `sLastRegionDevAddr[3]` | region headers + (the last LUT entry & ~1) |
| 0x34 | `sBGObjBaseDevAddr` | the special object |
| 0x38 | `sContextStateDevAddr` | the context state |
| 0x3c | `sPIMTableDevAddr` | the PIM table |
| 0x44, 0x50, 0x5c | context control, OTPM, tail pointers [3] | shared by the RT data |
| 0x68 | `ui32TailSize` | *P* × *P* × 8 |
| 0x6c | `sRTStatusDevAddr` | the address of +0x70 |
| 0x70 | `ui32CommonStatus` | 0x10 (after a render, measured: 0x11) |

The last region LUT, for macro tile column *mx* and row *my* (word *mx* × *M* + *my*): with
(*lx*, *ly*) the macro tile's last on-screen tile within it and *MT* its index,
`12 × (TX × (TY × MT + (ly & ~3)) + (lx & 3) + (lx & ~3) × 4 + (ly & 3) × 4)`, `| 1` if the
macro tile's first tile is on screen. The order of tiles in a region header array: macro
tiles column by column, in each rows of 4 × 4-tile blocks, in each block row by row.

The special object (words): 0–2 0 (the microkernel takes the background object's PDS state
from the command's `aui32SpecObject`, not from here: measured, they stay 0 and the render
works); 3–8 for rotation 0: 0, 0, `BGObjUCoord` (1.0), 0, 0, 1.0; 9 2; 10 0; then three
vertices, x | y << 16 in fixed point and z 1.0: `B << 16 | B`, 1.0, `B | Xr << 16`, 1.0,
`B << 16 | Yr`, 1.0, with `Xr = (W + 0x400) × 16 − 8` (W in pixels), `Yr` likewise, `B`
0x3ff8, up to 2048 pixels (above: `(W + 0x800) × 8 − 4`, 0x3ffc). The RT data's
`ui32BGObjPtr1` = `((special − PB heap base) & 0x0fffffff) >> 4 | 0x02000000` is the 3D
register `ISPBgObjTag`.

### 1080 × 1920

34 × 60 tiles; mode 0, macro tiles of 20 × 32 tiles; last tile 33, 59; `MTileStride` 0x280;
*W* 40; tail pointers 0x8000 bytes each, region headers 0x7900 each; LUT 0x1df5, 0x3835,
0x591d, 0x735d, last index 3. `TEMTile1` 0x05014014, `TEMTile2` 0x08020020, `TEScreen`
0x0003b021, `MTEScreen` 0x0077f437; special object vertices 0x3ff83ff8, 0x83783ff8,
0x3ff8b7f8.

## A frame's programs (`libGLESv2`)

`SetUSEExecutionAddress` (*U*): `(((a − base) >> 23) + index) & 0xf | ((a − base) & 0x7fffff)
>> 3 << 4`. Pixel code is relative to the pixel USSE heap (0xf9000000) with index 0, vertex
code to the vertex USSE heap (0xfe000000) with index 10. PDS addresses are absolute.

GLES draws `glClear` as a real primitive, which needs the vertex path. A first render does
without: it draws only the ISP background object, which GLES uses to keep the last frame's
contents, sampling a surface through the TAG.

### The VDM control stream of an empty scene (`OutputTerminateState`)

11 words; `sTABufferCtlStreamBase` points at the first:

    SA >> 4 | 0x40000000,  (SA data >> 4) << 27 | 0x0000e100     pixel secondary update
    D >> 4  | 0x40000000,  (D data >> 4) << 27 | 0x02024201      dummy state, three times
    D >> 4  | 0x40000000,  (D data >> 4) << 27 | 0x02026201
    D >> 4  | 0x40000000,  (D data >> 4) << 27 | 0x02028201
    T >> 4  | 0x60000000,  (T data >> 4) << 27 | 0x02022201      terminate
    0xc0000000                                                   end of stream

The terminate PDS program (T, 48 bytes of data): 0x2000, 0, 0, 0, the terminate region (last
tile row | last tile column << 16: 0x0021003b), 0x100, 0, 0, *U*(terminate USSE), 0, 0, 0;
code 0x070181a6 0x070581a6 0x070801a5 0xaf000000. The dummy state program (D) is the same
with word 0 0x800 and word 4 0. The terminate USSE: `phas` (`0x00000000 0xfa440700`),
`0xa0000000 0x50a11009` (mov), `0xa0200000 0xfb2f4000` (emit state, end). The SA update PDS
(16 bytes of data): *U*(dummy), 0, 0, 0, code 0x070001a5 0xaf000000; the dummy USSE
`0x00000000 0xfa4c0700`.

### The pixel event and the PBE (`SetupPixelEventProgram`)

The PBE emit state for a strided 32-bit surface: e0 = format (0x00100000 for ARGB and XRGB
8888) | 0x10000 (colour written: not `bZOnlyRender`); e1 = address | rotation; e2 = (stride
in pixels − 1) >> 1; e3 0; e4 0; e5 = (W − 1) | (H − 1) << 12; sideband 4 (| 8 to dither).
1080 × 1920: 0x00110000, the address, 0x21b, 0, 0, 0x0077f437.

The end-of-tile USSE (64 bytes): `phas`, then for e0..e5 `LIMM` register *i* (`v & 0x1fffff
| i << 21`, `0xfca00000 | (v >> 21 & 0x1f) << 4 | (v >> 26) << 12`), then the emit:
`(sideband & 0x3f) << 22 | 0x00200082`, `(sideband & 0x3000) << 10 | (sideband >> 3) &
0x1f8 | 0xfb240000`. The end-of-render one: the same with e4 = (e4 & 0xff000000) | 1 and
e5 = e5 & 0xff000000.

The pixel event PDS program is `g_pui32PDSPixelEvent` from `libsrv_um.so` (100 bytes) with
its data patched: words 0, 1 *U*(end of tile), 0; 2, 3 *U*(end of render), 0; 4–6 *U*(PT
off: the dummy), 0, 0; 9 0x30000. Registers: `EDMPixelPDSExec` its address (raw, as the
transfer queue's `SGXTQ_SetupPixeventRegs` also writes it, `& 0xfffffff0`), `Data` 3
(0x30 >> 4), `Info` 0x4000.

### The background object (`SetupBGObject`)

Its pixel PDS program (32 bytes of data): *U*(code), 10, 0, iterator 0xf800, TAG words
t0–t3; code 0x070001b5 0x07040c02 0x07041004 0xaf000000. TAG words for a strided surface,
*s* = stride in pixels − 1: t0 = `(s << 9 & 0xe00) | (0x1e0090 & 0xf801f1f9) | (s << 14 &
0x7fe0000) | (s >> 12 & 6)`; t1 = `(0x0c000000 | (H − 1) | (W − 1) << 12) & 0x1fffffff |
0xc0000000`; t2 the address; t3 the format (XRGB8888 0x50000000, ARGB8888 0x10000000).
1080 × 1920: t0 0x010c0e90, t1 0xcc43777f. Its USSE: `phas`, `0xa0000000 0x50a50009`
(output ← the sampled texel). Its secondary program is the SA update's. The command's
`aui32SpecObject`: `sec >> 4 | 1 << 27`, `0x08018000 | 0x4000 if sec ≥ 0x80000000 | 0x2000
if prim ≥ 0x80000000`, `prim >> 4 | 2 << 27` (word 1 0x0801e000 with both in the PDS
heaps).

### A primitive: the clear (`SendClearPrims`)

GLES's `glClear` draws a primitive through the whole TA path, the shortest one there is. The
program generators it calls are pure functions, so their output is taken by running them:
`libGLESv2` loaded at 0x10000 under Unicorn (ARM), its relocations applied, each generator
called with the arguments GLES gives it (a script, not in the repository; the words below
are what it printed). Three parts, all in the VDM control stream before the terminate:

**The MTE state block.** For a colour-only clear (`ui32ClearFlags` 1, no depth, no stencil,
no region clip), 10 words in the PDS vertex buffer: header 0xd443 (bit 0 ISP A, 1 ISP B, 2
stencil word, 6 the PDS words, 7 region clip words), ISP A 0x01d00200 (0x01c00200 with a
depth write; 0x100000 = no depth write), ISP B colour mask << 12 (0xf000), the three PDS
words of the pixel program (as `aui32SpecObject`: the dummy secondary, the flags word, the
primary), then 0x08001800, 0x10000, 0, 0 (the vertex output format: position and one
colour).

**Its copy into the MTE** (`WriteMTEStateCopyPrograms`). A PDS program DMAs the words into the
primary attributes and starts the state emit USSE program for that count:

    data  state address, (count − 1) | dest << 8, 0, 0, U(emit), 0, 0, 0      (32 bytes)
    code  0x07018113 0x070401a5 0xaf000000

(`EncodeDmaBurst`, one burst up to 256 words). The emit programs (`InitSpecialUSECodeBlocks`
writes those for 1 to 24 words): `phas`, `0xa0000000 0x50a10009 | (count − 1) << 12` (one
`mov` of *count* attributes to the outputs), `0xa0200000 0xfb2f4000` (emit, end). The VDM
state update that runs it (`SetupStateUpdate`): `copy >> 4 | 0x40000000`, `(32 >> 4) << 27 |
0x02022200 | (count + 3) >> 2` on USE pipe 0 (the pipe is GLES's `ui32CurrentOutputStateBlockUSEPipe`
+ 0x2000, which the terminate stream's dummies take as 1, 2, 3 after it).

**The vertices and the primitive block** (`SetupVerticesAndShaderForClear`). Vertices of 16
bytes, x, y in pixels, z, the packed colour; below 1534 pixels either way three vertices
(0, 0), (2*W*, 0), (0, 2*H*), else four and a strip. Indices 16-bit, 0 1 2 (3). The vertex
program (`USEGenWriteSpecialObjVtxProgram`, `USEGEN_CLEAR_PACKEDCOL`; position independent):

    0x00000000 0xfa440700   phas
    0xa0000000 0x50a12009   mov o0..2 ← pa0..2
    0x420400c0 0x38820501   mov o3 ← 1.0
    0xa0840180 0x40a00185   unpack pa3 byte 0 → o4 (float)
    0xa08d4181 0x40a00189   byte 1 → o5
    0xa0d68182 0x40a00185   byte 2 → o6
    0xa0dfc183 0x40a00189   byte 3 → o7
    0xa0200000 0xfb275000   emit the vertex, end

Its PDS program (`PDSGenerateVertexShaderProgram`, one stream of stride 16, one 16-byte
element to attribute 0, task control *U*(vertex program), 0, 0):

    data  vertices, 3, 16, 0, U(vertex), 0, 0, 0                              (32 bytes)
    code  0x67800072 0x2f0191a3 0x030401f5 0xaf000000

The primitive block, 6 words: `count | 0x81c00000` (`| 0x0c000000` for the four-vertex
strip), `indices & ~1`, 0x70000000, 0x003fffff, `vertex PDS >> 4 | 0x70000000`, `(32 >> 4)
| 0x05800200`.

**The pixel side** (`SetupFragmentShaderForClear`): `PDSGeneratePixelShaderProgram` with task
control *U*(code), 6, 0, one FPU iterator 0x03c0a00f (the colour, packed) and no texture:

    data  U(code), 6, 0, 0x03c0a00f                                           (16 bytes)
    code  0x070001b5 0x07040c02 0xaf000000

and the code for colour mask 0xf, `USEGenWriteClearPixelProgram`: `phas`, `0xa0000000
0x50a50009` (the output ← primary attribute 0, the iterated colour). The other masks' code
(`InitClearUSECodeBlocks`) is `phas`, `0xa0000000`, `mask << 11 | 0x90b40601`.

### A draw's state (`GLES2EmitState`, `ValidateState`)

The MTE state header names the words that follow, in this order: 0x1 ISP A, 0x2 ISP B, 0x4
ISP C, 0x38 the back face's ISP A, B, C, 0x40 the three PDS words, 0x80 the region clip
(2), 0x100 the viewport (6), 0x200 a word 0.0, 0x400 the output selects, 0x800 1e-5, 0x1000
the MTE control, 0x4000 and 0x8000 the texture coordinate selects and their precision. The
clear's 0xd443 is ISP A, B, the PDS words, output selects, MTE control, both texture words.

- **Viewport** (`ApplyViewport`, `ApplyDepthRange`): x centre `x + w/2`, x scale `w/2`, y
  centre `H − (y + h/2)` (GL's y from the bottom; with `PVRSRV_FLIP_Y` `y + h/2`), y scale
  `−h/2`, z centre `(far + near)/2`, z scale `(far − near)/2`, as floats.
- **MTE control** (`ValidateState`): 0x88000, 0x88001 or 0x88002 by cull mode; the clear's
  0x10000 takes positions in pixels.
- **ISP A**: the line width − 1 at bit 28; the depth compare at bit 22 (`glDepthFunc`: the GL
  enum − 0x200, so never 0, less 1, equal 2, less or equal 3, greater 4, not equal 5,
  greater or equal 6, always 7) and 0x100000 for no depth write (`glDepthMask`), 0x01d00000
  without a depth test (compare always, no write), 0x200 (ISP B follows) or 0x300 (and ISP C, the stencil); the primitive type in
  bits 15–17 (`aui32GLES2PrimToISPPrim`: 0 for triangles, 0x8000 lines, 0x18000 points).
  ISP B: the colour mask << 12, the depth bias.
- **Output selects** (`LinkVertexFragmentPrograms`): the vertex's size in words << 24, 0x1000,
  0x100 with a point size; the clear's 0x08001800 has 8 words and 0x800, the colour V0.
  GLES2's own varyings are texture coordinates (3 bits each in the selects).
- **Iterators** (`SetupIteratorsAndTextureLookups`, in `SetupUSEFragmentShader`): 0xf, the
  coordinate at bit 12 (0xa000 the colour V0, 0xd000 the position, texture coordinate *n* at
  its iterator position), 0x01000000, (dimensions − 1) << 22 (0x01c00000 for V0), 0x100000
  for a float result, 0x20000000 half float, 0x10000000 C10, 0x0c000000 always, and
  0x02000000 on the last iterator. The clear's 0x03c0a00f lacks 0x0c000000 and is flat
  (the first vertex's colour); 0x0fc0a00f is interpolated. Measured: without the last flag
  (0x0dc0a00f) the 3D pass never completes.

### The kick's other values (`ScheduleTA`)

`ISPBGObjDepth` 1.0, `ISPBGObj` 0x300, `ISPIPFMisc` 0x000f0000, `ISPPerpendicular` and
`ISPCullValue` 0x1e3ce508, `ISPDBias` 0xe9, `ZLSCtl` 0 without a depth buffer (it works),
separate stencil, `PixelBE` 0, triangle split threshold 0x40, `MTECtrl` 0xa2.

## Bare metal (`drivers::sgx_render`, `gpu_render_test`)

The scene above: the empty VDM stream; the background object sampling a source surface the
CPU fills; the end-of-tile program writing each tile into the framebuffer the bootloader
left on the screen (mapped into the general heap). Kick flags 0x0003020f (GLES's 0x0143022f
less the visibility test and the TA/3D sync object) give command flags 0x63, render flags
0x400 | frame << 14, `TEPSG` 0x400000.

What it took beyond GLES's values:

- **`ISPIPFMisc` bit 8 (0x100)**, which the transfer queue sets: process empty tiles. GLES
  never needs it, as its frames always hold a clear primitive. With an empty TA stream every
  region is empty, and without it the ISP skips every tile: the render completes and writes
  nothing.
- **Kick flag 8** (a known colour space). Without it `SGXKickTA` sets render flag 0x10
  (`bZOnlyRender`), and the tiles are written with something other than the pixel
  program's output (768 of 2073600 pixels right).
- The status words and the framebuffer cache consistent (0xf), so that the GPU's writes
  bypass its system level cache.

Measured (1080 × 1920, 350 MHz): the TA and the render complete about 6 ms after the kick
(both status words arrive together); every one of the 2073600 pixels of the framebuffer is
the source's, with each RT data in turn. The microkernel writes
`HWRenderDetails.ui32RenderFlags` (+0x108) from the command itself, counts the render in
`ui32CompleteCount`, and sets the RT data's `ui32CommonStatus` to 0x11; no BIF fault, no
assertion.

The triangle (`Scene::new` with a `Triangle`): the stream above with the clear's state
update and primitive block in front of the SA update, the background object still drawn
first. Measured: the triangle exact (every pixel more than 2 pixels inside drawn, every one
more than 2 outside untouched), 6.3 ms, 13 PB pages allocated, region headers written by
core 0 only. Its colour is flat, vertex 0's, and byte 0 of the packed colour is red
(`0xff0000ff` → 0xff0000): the clear's FPU iterator is the flat one (see "A draw's state"). The
microkernel writes the command's `aui32SpecObject` into the special object's first words.

Gouraud shading and the viewport (the state block above with the iterator 0x0fc0a00f; the
viewport words and MTE control 0x88000): the same triangle, (540, 400), (950, 1450),
(130, 1450), red, green, blue, drawn three ways: flat in pixels, Gouraud in pixels, and
Gouraud from normalised device coordinates through a viewport of 880 × 1200 at (100, 300).
Measured, each: every pixel inside drawn, every one outside untouched; flat, every pixel
inside exactly red; Gouraud, every one of the 424372 within 1 in each channel of the
barycentric blend (the centre 0x555555), the same through the viewport. 6.3 to 6.5 ms.

Depth and several triangles in a kick: each triangle its own state update and primitive
block, in drawing order (all on USE pipe 0), ISP A with the depth compare and write. The
ISP keeps each tile's depth on chip, starting from the background object's 1.0: a depth test
within one render needs no depth buffer in memory (`ZLSCtl` stays 0). Measured, through the
viewport: a near red triangle (z −0.5) drawn before a far blue one (0.5) that overlaps it;
without the test the blue one is on top, with less and depth writes the red one; and with
the blue one tilted through the red one's depth (z −0.8 to 0.8) the two meet along the
predicted line. Each against a reference rasteriser that resolves the depth test in drawing
order: every checked pixel right (485314 drawn, 1567843 the source's; pixels within 2 of an
edge or 0.002 in depth not checked), 6.5 ms.

## A vertex program of our own (`drivers::usse`)

The SGX544 is a `VEC34` core, and that changes the instruction set from the SGX535's:
`libusc`'s assembler (`UseAssembleInstruction`) rejects the scalar `fmad` there unless it is
half of a dual-issue pair through the internal registers. Single precision arithmetic is
the vector `vmad`, two 32-bit lanes an instruction (x and y of a register pair: the write
mask takes only those for F32, `EncodeVecDestinationWriteMask`). The encodings below were
found by running the assembler under the emulator (core table entry SGX544 revision 0x73)
and are checked against its output at compile time; every one has the skip-invalid flag
(bit 23 of the second word), as `libGLESv2`'s generated vertex code has.

- **`limm`** d, v: `v & 0x1fffff | d << 21`, `0xfca00000 | (v >> 21 & 0x1f) << 4 | (v >> 26
  & 0xf) << 12 | (v >> 30) << 16 | D` (D: 0 temporary, 1 output).
- **`mov`** d, s (no repeat): `0x20000000 | S << 30 | d << 21 | s << 7`, `0x50810008 | D` (S:
  0 temporary, 2 primary attribute). With a repeat `libusc` and `libGLESv2` differ in bit
  21 of the second word; measured, both repeat the same (`gpu_render_test` probes 54–59:
  `mov.rpt3 r0, r4` copies r4..r6 to r0..r2 with the bit and without; docs/usse.md, "Words
  by other hands").
- **`vmad`** d.mask, a.sa, b.sb, c.sc (d = a × b + c, every register number even, halved in
  its field): word 0 `B << 31 | C << 29 | d/2 << 22 | (sb & 3) << 20 | (sa & 3) << 18 | a/2
  << 12 | b/2 << 6 | c/2`; word 1 `0x00800000 | (sa >> 2) << 21 | sc << 13 | (sb >> 2) << 12
  | mask << 7 | A << 2 | D`, with A, B, C set for a primary attribute. A swizzle reads, for
  each lane, a component of the source's four registers; xxxx 0, yyyy 1, zzzz 2, wwww 3,
  xyzw 4 on every source (the others differ between sources).

A program's temporaries are allocated by the PDS task control word that starts it:
`(temps + 3) >> 2 << 24` with the code address (`WritePDSVertexShaderProgramWithVAO`). They
also change the primitive block's last word (`CalculateVertexDMSInfo`): with *P* primary
attributes and *T* temporaries, *R* = *P* + *T* (+ 4 if (*R* + 3) & 0xc is 0), and the
field at bit 9 is (4*R* + 15) >> 4: 1 for the clear's program, 3 with 8 temporaries. Word 2's
vertex count stays 8 (0x70000000): the core has 0x8c0 attribute registers.

The program (`transform_vertex_code`) is the clear's with the copy of the position replaced
by a 2D affine transform, before the viewport: first the matrix columns and offset by `limm`
into r0..r5, then `vmad r6.xy, r0, pa0.xxxx, r4` and `vmad o0.xy, r2, pa0.yyyy, r6`, then `mov
o2, pa2` for z. (Now the constants are uniforms: see "Uniforms" below.) Measured through the viewport: the Gouraud triangle turned 30° and scaled
0.7, and the intersecting pair (depth less) turned −20° and scaled 0.9 about an off-centre
point, every checked pixel as the reference rasteriser has them with the transform applied to
the corners (206678 and 391613 pixels drawn, worst error 1 per channel), 6.5 ms.

## A pixel program of our own

The FPU iterator gives the colour as four floats in pa0..pa3 (red, green, blue, alpha, from
byte 0 up) with its float flag 0x100000: 0x0fd0a00f Gouraud, 0x03d0a00f flat. The scalar
`pcku8f32` is rejected on this core like `fmad`; the vector pack is:

- **`vpcku8f32`** d, a, b, swizzle (with the scale flag, 0..1 to 0..255; x, y from the pair
  *a*, z, w from the pair *b*): word 0 `A << 31 | B << 29 | d << 21 | s3 << 19 | s1 << 16 |
  s2 << 14 | 0x40000 (scale) | a/2 << 8 | (s0 >> 1) << 7 | b/2 << 1 | s0 & 1`, word 1
  `0x40800000 | 6 << 9 (F32 source) | 0xf << 2 (all four bytes) | D`, 0x100000 more to end
  the program. A destination of primary attribute is bank 2 (D = 2) for `limm`, `mov`,
  `vmad` and `vpck` alike.

The temporaries go in the pixel PDS program's task control word as for a vertex program.
The primary attributes *P*, temporaries *T* and secondary attributes *S* also set the DMS
info in the MTE state's PDS words (`CalculatePixelDMSInfo`, ported as it is to `pixel_dms`
and checked against the blob under the emulator over 14400 combinations, with 0x8c0 attribute
registers): the pixel's registers ((*P* + *T* + 3) & ~3) / 4 at bit 27, the pixels a USSE task
takes at bit 22 (16 as 0), (*S* + 31) / 32 at bit 17, the blocks those pixels go in − 1 at bit
15. 0x08018000 for the clear, 0x21818000 for 4 primaries and 12 temporaries, 0x08038000 for
the texture program below. (The first port of this, `((P + T + 3) >> 2) << 27 | 0x18000`,
came from a run where the emulator's integer division was a stub that returned its
dividend: bits 22–26 were always 0, 16 pixels a task, which the colour program ran with.)

The program (`colour_pixel_code`): first the scale and bias by `limm` into r0..r7, `vmad r8.xy,
pa0, r0, r4` and `vmad r10.xy, pa2, r2, r6`, `vpcku8f32.scale pa0, r8, r10`, then the clear's
`mov o0, pa0` (0xa0000000 0x50a50009), which ends it. (Now the scale and bias are uniforms.) Measured: the colour through floats
unchanged (as the 8-bit path, worst error 1), each channel graded differently together with
our vertex program's 30° turn, and the intersecting depth pair inverted: every checked pixel
right, 6.5 ms.

## A texture sample of our own

The USSE samples a texture itself (a dependent read) with `smp2d d, coord, state, drc`: the
coordinates a pair of floats, the state four TAG words in registers, the texel back through a
data-return counter that `wdf` waits on. `libGLESv2` puts those words in the secondary
attributes (`WritePDSUSEShaderSAProgram`): each TAG word ANDed with `auMask` and ORed with
`auWord` from the shader patcher (`CreateHWShader`), which change only the chunk format
(word 1 bits 24–28), the extended format (word 0 bit 31), the swizzle (word 3 bits 28–30)
and normalisation to float (word 3 bit 31). For a 32-bit texel returned as it is, the
background object's TAG words serve unchanged.

- **The secondary program** writes the words with the PDS's direct attribute writes
  (`PDSGenerateStaticPixelShaderSAProgram`, run under the emulator, four words at offset 0
  and the dummy USSE kick): data *U*(dummy), 0, 0, 0, then each word with its register << 8
  (t0, 0x000, t1, 0x100, t2, 0x200, t3, 0x300); code 0x070001a5 0x070581a6 0x07601b06
  0x070981a6 0x07602b06 0xaf000000; 48 bytes of data. It replaces the dummy secondary in the
  MTE state's PDS words, and the DMS info counts 4 secondaries (`pixel_dms(4, 0, 4)`).
- **The pixel program**: `phas`, `smp2d.skipinv pa0, pa0, sa0, drc0`, `wdf drc0`, the clear's
  `mov o0, pa0`. The coordinates come from the colour iterator as floats (0x0fd0a00f): the
  vertex colour's red and green bytes, 0 to 255 for 0.0 to 1.0, so the vertex side is
  unchanged.
- **The end of a program** is bit 18 of the last instruction's second word, what
  `libGLESv2` ORs into a compiled shader's last instruction (0x40000, `SetupUSEFragmentShader`)
  and what `libusc` sets for its flags-1 bit 17. Measured: the same program ending with
  `libusc`'s bit 2 instead (bit 20, which the assembler first took for the end) never ends;
  the TA completes, the 3D pass does not, and the next kick finds the GPU stuck.

Measured: the source mirrored left to right onto the red, green and blue triangle, and the
same turned 30° by our vertex program (the texture turns with it): every checked pixel the
source's texel where the interpolated coordinates point, worst error 1 per channel (pixels
within 1.5 texels of the pattern's blue squares' edges not checked: the filter is not known),
6.3 ms a render.

## Many triangles in one primitive block

`glDrawElements` (`DrawElementsIndexBO`, `GLES2EmitState`) draws any number of triangles with
the same 6-word block as the clear's single one: word 0 `count | 0x81c00000 | VDM primitive
type` (`aui32GLES2PrimToVDMPrim`; the count field 22 bits, and GLES splits a draw into
batches of at most 0x3fffff indices), word 1 the index address (`& ~1` for 16-bit indices,
`& ~3` for 32-bit), word 2 the index offset ORed with the DMS word (0x01000000 more for 32-bit
indices, which GLES also takes when offset + count passes 0x10000), word 3 0x3fffff, words 4
and 5 the vertex PDS program as before. One MTE state update before it serves every triangle.
The vertex PDS program is unchanged: its DMA count (3, four words a vertex) is per vertex, and
the vertex program runs once for each vertex an index names.

Bare metal (`Mesh`, `Scene::new` takes meshes; a `Triangle` is a mesh of indices 0, 1, 2): a
grid of 6 × 8 quads, 96 triangles from 63 shared vertices, 288 16-bit indices in one block.
Vertex (*i*, *j*) has red *i*/6, green *j*/8 and blue on every other vertex, so that a triangle
given the wrong corners shows in the wrong colours. Measured through the viewport: the grid,
the grid turned 30° by our vertex program, and the grid sloping in depth (−0.8 to 0.8) with the
near triangle drawn after it, depth less. Every checked pixel as the reference rasteriser has
it (778240, 359808 and 767004 pixels drawn, worst error 1 per channel), 6.5 ms a render, the
region headers written by all three cores.

**Where the iterators sample.** The ISP decides coverage at the pixel's centre, but the colour
(and so a sample's texture coordinates) is iterated at its top left corner, (*x*, *y*) rather
than (*x* + ½, *y* + ½). With the turned grid, where blue changes 2.7 a pixel, a reference at the
centre was off by 3 on 77% of the pixels; at the corner, six printed pixels matched exactly and
every pixel is within 1. The earlier scenes' colours change at most 2 a pixel, inside the
check's tolerance, so they never showed it.

## Uniforms

`libGLESv2` keeps a shader's constants out of its code: `WritePDSUSEShaderSAProgram` writes the
values the patched shader asks for (`psRegConstLoads`: each uniform's float to its secondary
attribute) into a buffer in GPU memory, and makes a PDS program
(`PDSGeneratePixelShaderSAProgram`, for vertex and pixel programs alike) that DMAs the buffer
into the secondary attributes (`EncodeDmaBurst`: address, `(count − 1) | first register << 8`,
up to 256 words a burst, up to 3 bursts) and starts a USSE program after it: the shader's
secondary program if it has one, else the dummy (`phas.end`). Run under the emulator, with one
burst and the dummy:

    data  values, count − 1, 0, 0, U(dummy), 0, 0, 0                         (32 bytes)
    code  0x07018113 0x070401a5 0xaf000000

the same words as the MTE state copy (whether a burst lands in primary or secondary attributes
is the kind of program it runs as). Without any values it is the dummy secondary, 16 bytes.

- **Pixel**: the program is the pixel secondary, named by the MTE state's PDS words; the DMS
  info counts the secondaries (`(count + 31) >> 5` at bit 17, `pixel_dms`).
- **Vertex**: the program is started by a VDM state update before the primitive block
  (`SetupStateUpdate` with no MTE state): `program >> 4 | 0x40000000`, `(data size >> 4) << 27
  | 0xe100 | (count + 3) >> 2`. The terminate stream's first update is this one with the dummy.
  `CalculateVertexDMSInfo` takes the secondaries only for word 2's vertex count, which stays 8
  for a few of them.

`vmad` reads a secondary in its second and third sources (its first takes only temporaries and
primary attributes). Bare metal: the transform as `vmad r0.xy, pa0.xxxx, sa0, sa4`, `vmad
o0.xy, pa0.yyyy, sa2, r0` (sa0..sa5 the columns and the offset, a pair each), 2 temporaries;
the colour as `vmad r0.xy, pa0, sa0, sa4`, `vmad r2.xy, pa2, sa2, sa6`, `vpcku8f32.scale pa0,
r0, r2` (sa0..sa3 the scale, sa4..sa7 the bias), 4 temporaries; each line checked against
`libusc` (`usse check`). One program each, whatever the values. Measured: all 16 scenes as
before, every checked pixel right with the same counts (worst error 1), 6.1 to 6.5 ms a render.

## Texture coordinates as a varying

GLES2 hands a vertex shader's varyings to the pixel side as texture coordinates, never as the
colours V0 and V1 the clear uses. `LinkVertexFragmentPrograms` sets the MTE state's words for
them: output selects `0x1000 | size << 24`, the size 4 for the position plus each texture
coordinate's dimensions (0x100 and one more word with a point size); texture coordinate
selects, for coordinate *n*, 1 (two dimensions), 5 or 3 (three), 7 (four) at bit 3*n*; the
precision word bit *n* set for medium or low precision, clear for high (F32). The vertex
program writes the coordinates after the position, *n* in order.

On the pixel side (`SetupIteratorsAndTextureLookups`, inlined in `SetupUSEFragmentShader`)
an iteration of texture coordinate *n* is the FPU iterator `position << 12 | 0x0100000f |
(dimensions − 1) << 22`, the position the varying's index among those linked; F32 has no
format bit (F16 0x20000000, C10 0x10000000), then GLES's 0x0c000000, and 0x02000000 on the
last. Texture coordinate 0 in two dimensions: 0x0f40000f, into pa0 and pa1.

The vertex PDS program (`PDSGenerateVertexShaderProgram` under the emulator) takes a wider
vertex in the same code: one element of 24 bytes is data words `vertices, 5, 24` (the size in
words − 1, the stride) where 16 bytes were `3, 16`. `CalculateVertexDMSInfo` under the
emulator for 6 primaries: word 5 `0x05800000 | ((4R + 15) >> 4) << 9` as before with *R* the
primaries and temporaries; the output size (6 words) gives the same 0x05800000 as 8.

Bare metal: every vertex is now x, y, z, colour, u, v (24 bytes, pa0..pa5). A mesh with a
texture has a vertex program that writes the position and then `mov o4, pa4`, `mov o5, pa5`
(output selects 0x06001000, texture coordinate selects 1), and the texture pixel program as
before with the iterator 0x0f40000f in place of the colour's. Measured, with the colours handed
to the GPU inverted so that a sample where the colour points would show: the source mirrored
onto the triangle, the same turned 30°, and the whole source mapped over the grid of 96
triangles turned 30° (one primitive block, coordinates i/6, j/8 at the grid's vertices): every
checked pixel the right texel (328120 on the grid, worst error 1); the other 14 scenes as
before, 6.1 to 6.5 ms a render.

## The colour and a texture together

GL's `GL_MODULATE`: the texel times the interpolated vertex colour. GLES2 links it as two
varyings, so the pixel program gets two FPU iterators:

- the colour as texture coordinate 0 in four dimensions, floats, into pa0..pa3: `0x0dc0000f`;
- the texture coordinates as texture coordinate 1 (1 << 12) in two, the last, into pa4, pa5:
  `0x0f40100f`.

The vertex program writes the colour unpacked to o4..o7 and the coordinates to o8, o9; the MTE
output selects are 10 words (`0x0a001000`) and the texture coordinate selects 0xf. The vertex
DMS word 5 must hold the output size: `(outputs.div_ceil(4) * 2 + 1) << 24`, 5 up to 8 outputs,
7 up to 12 (`CalculateVertexDMSInfo`); with 5 for 10 outputs the pixels outside the triangles
went wrong.

The pixel PDS program (`PDSGeneratePixelShaderProgram` under an emulator): the task control
and the two iterators as data (32 bytes), and a DOUTI per iterator in the code,
`0x07040c32 0x07041112`. Bits 4..5 are the layer's size in words less one (`aui8LayerSize`,
which `WritePDSPixelShaderProgram` sets from the input load's data size): 3 for the colour, 1
for the coordinates. With 0 there (one word each), the coordinates arrived a register late:
pa4 held 0 and u was in pa5 (measured).

The sample itself does not give floats from a byte texture: `smp2d.f32` gave values such as 0 and
0x4300007e (measured). Libusc rejects the scalar unpacks on this core as it does the scalar
pack, so the texel is sampled packed, as for a plain texture, and unpacked by the vector
`vpckf32u8.scale` (0..255 to 0.0..1.0, two lanes an instruction; see docs/usse.md):

```
smp2d r0, pa4, sa0, drc0
wdf drc0
vpckf32u8.scale r2, r0, xyzw
vpckf32u8.scale r4, r0, zwzw
vmul r2.xy, r2, pa0
vmul r4.xy, r4, pa2
vpcku8f32.scale pa0, r2, r4, xyzw
```

then the clear's `mov o0, pa0`. Measured: the whole source mapped over the 96-triangle grid
turned 30°, each corner coloured (its red and green swapped, blue 0x80): every checked pixel
the texel times the colour (328120, worst error 1), 6.5 ms a render; the other 17 scenes and
the depth renders as before.

## Depth across renders

The ISP keeps depth on chip, per tile; the ZLS (Z load/store) moves it to and from memory at
the start and end of each tile. `libGLESv2` gives a window surface a depth buffer of 4 bytes
a pixel over the size rounded up to 32 (`ScheduleTA`, a 32-bit float per pixel, tile after
tile in rows: a tile's 32 × 32 values are 4 KiB, a row of tiles the tiles across × 4 KiB),
its stencil after it at that size. `ISPZLSCtl`:

| bits | |
|---|---|
| 0x2, 0x4 | the load and the store enabled (`SetupZLSControlReg` sets 0x4002 and 0x40004 together) |
| 3.. | the tiles across − 1 (the buffer's stride) |
| 0x111000 | always, for a 32-bit float depth buffer |
| 0x4000, 0x40000 | the depth load, the depth store |
| 0x2000, 0x20000 | the stencil load, the stencil store |

`SGXKickTA` turns the addresses into the render details' registers: `BIFZLSReqBase` (0x10) the
lowest of the load and store addresses `& 0xfff00000` (when `ZLSCtl & 0xe00000 < 0x800000`
or `ZLSCtl & 0x100000`; else the PB's base), and each base register its address less that,
`& ~0xf`, the stencil's with 1 for a separate stencil (`(0 − base) & ~0xf | 1` with no stencil
buffer, as `ScheduleTA` passes 0). `ScheduleTA` sets kick flag 0x80000 when a depth load base
is set (0x100000 for stencil): render flag 0x80 (0x100). Without it, the microkernel moves no
depth, whatever `ZLSCtl` says (measured: the buffer untouched). `ZLSCtl & 0x100000` also sets
0x2000000 in the TA's `TEPSG`.

Bare metal: `create_depth` allocates the buffer (general heap, cache consistent), and `kick`
takes a `DepthPass` (the buffer, and whether to load it first; it always stores). Measured on
the three cores: with `ISPIPFMisc` 0x100 (processing tiles no primitive reaches, which the
renders without depth use for the background object there), one core goes to tile (127, 127),
(−1, −1) in 7 bits, and faults 0x115D000 past the buffer's start (wherever the buffer is), and
the render never ends. `libGLESv2` never sets 0x100 (`GLES2InitRegs`: 0xf0000), so a render
with a depth buffer leaves those tiles alone: no background, no load, no store. The tiles a
triangle reaches are drawn, loaded and stored.

The test, `gpu_render_test`: the buffer set to 1.0 by the CPU (the depth clear), then three
renders, each its own kick:

- The near red triangle (z −0.5, depth less), stored. Every checked pixel right, the
  pixels of the 1750 tiles no triangle reaches still the clear colour, and the buffer 251510
  values at the near triangle's 0.25, the rest 1.0.
- The far blue triangle (z 0.5) over it, loading that depth. The near triangle is not drawn
  again, yet the blue one shows only where it was not: every checked pixel right against the
  reference rasteriser started from the near triangle's depth.
- The far triangle again, storing without the load: whole. The buffer 363070 values at 0.75;
  the near triangle's 0.25 remains in the tiles the far one does not reach.

About 6.5 ms a render, as without depth.

## A render a frame

For animation each frame needs its own scene: its vertices, its uniforms, maybe its programs.
`sgx_mem::Memory` hands out pages upwards and never frees them, so a scene a frame would use
it up. `Memory::mark` takes where the allocation stands, `Memory::release` goes back to it:
every page mapped since is unmapped (`Mmu::unmap`; the page tables stay), and the physical
region and each heap's addresses are used again from there, a stack. The GPU sees the change
after `Mmu::sync` and the BIF's caches invalidated: the kernel owes
`SGXMKIF_CC_INVAL_BIF_PT | INVAL_BIF_SL` when it unmaps (`MMU_InvalidatePageTableCache`),
sent with the next command. As the next frame's buffers land at the addresses the last one's
had, `INVAL_DATA` goes with them too, so that no GPU cache returns the last frame's words.

Waiting: the microkernel interrupts when a render is done (the SW event, `EVENT_STATUS`
0x4000, `ui32InterruptFlags` idle), after it wrote the status words. `sgx_render::wait` looks
at a status word with IRQs masked and sleeps in `wfi` if it is not there yet, so that an
interrupt between the look and the sleep is not lost (it ends the `wfi` at once). Each
frame asks for its own value (`0x3d000000 | frame`), so nothing is reset between frames. A
timer tick (100 Hz) also wakes it, which bounds a missed wake-up and lets the timeout be
noticed. Measured: four GPU interrupts a frame are taken this way (one with the CPU polling).

Cleaning up (`SGXCleanupRequest`): an `SGXMKIF_CMD_CLEANUP` in the kernel CCB, data word 0
the kind (`PVRSRV_CLEANUPCMD_RT` 1 for an RT data set, `RC` 2 for a HW render context, `PB` 5
for a PB descriptor, which the microkernel then stops holding as its current TA and 3D PB),
word 1 its device address. The microkernel answers in `HostCtl.ui32CleanupStatus` (+0x08):
`COMPLETE` 1, with `DONE` 4 or `BUSY` 2 (still in use: ask again). The host clears those bits
and owes `INVAL_BIF_SL | INVAL_DATA`. `destroy_target` sends the RT one, `destroy_context` the
RC then the PB one; then the memory may be released.

The test, `gpu_render_test`'s animation: a context and a target of its own (1108 KiB), then
240 frames, each the 96-triangle grid with the source sampled and modulated by the colours,
turned by 1/240 of a turn more (our vertex program's uniforms), built in GPU memory marked
before and released after:

- 183.7 frames a second without the checks: 0.45 ms to build a frame (25 pages), 5.0 ms from
  the kick to the render's status (worst 5.5).
- Frames 0, 1, 80 and 239 against the reference rasteriser: every checked pixel right, worst
  error 1.
- The cleanup of the target, the context and the PB: all `DONE`, 71 µs together. 277 pages
  handed back, GPU memory in use as before. The first context's copy afterwards: pixel exact.

## A program cache

Most of what a scene put in GPU memory was the same in every scene: the dummy programs, the
terminate's, the vertex and pixel code of each kind of mesh, the state emits. And every
buffer, even 24 bytes, took a page of its own, zeroed through the uncached view. Now:

- `Programs::new`, once: the dummy pixel and vertex programs and the dummy secondary, the
  terminate's USSE program and secondary update, the PT-off and background USSE programs, the
  six pixel programs (the clear's flat and Gouraud, the colour transform's flat and Gouraud,
  the texture's, the modulated texture's), each with its PDS program (the task control word
  and the FPU iterators depend only on the kind), the six vertex programs (with or without a
  transform, by three texture coordinate layouts), and the state emit for 1 to 16 words.
- `Output::new`, once per target, source and destination: the terminate's state programs
  (the target's last tile), the pixel event with its end-of-tile and end-of-render programs
  (the destination's PBE state), the background object's PDS program (the source's TAG state).
- `Scene::new`, a frame: the VDM stream, and for each mesh its MTE state, the copy and vertex
  PDS programs that name it, its vertices and indices, its uniforms and the secondary programs
  that load them, a texture's secondary (its TAG state).

`sgx_mem::Packed` hands out buffers of up to 1 KiB from one page open in each heap (16-byte
alignment, as the programs ask), larger ones a page of their own. Nothing needed the old page
alignment: every check is as before.

The animation: 4 pages a frame instead of 25, built in 108 µs instead of 447, 195.9 frames a
second instead of 183.7 (the render itself, 5.0 ms, unchanged). The whole test's GPU memory
17740 KiB instead of 19820.

## No tearing: a back buffer, flipped at the vertical sync

The renders went straight into the framebuffer FIMD1 scans out, so the screen showed frames
half drawn. Now two buffers: the bootloader's framebuffer and a back buffer of the same layout
(`GENERAL_HEAP`, cache consistent like the first, physically contiguous for the controller).
Each frame has its `Output` per buffer (the PBE state names the destination), and frame n
renders into buffer n mod 2.

The flip, as the kernel's `s3c_fb_pan_display`: `SHADOWCON`'s protect bit for the window set,
`VIDWxxADD0B0` and `ADD1B0` (start and end) written, the bit cleared
(`fimd::Window::set_buffer`). The controller copies them into its shadow registers at the
start of the next vertical sync, so a frame is never scanned from two buffers. Until then the
old buffer is still on screen and must not be drawn into; so after the flip the CPU sleeps
until the vertical sync, woken by FIMD1's frame interrupt (`VIDINTCON0`: `INT_ENABLE`,
`INT_FRAME`, `FRAMESEL0` vertical sync; pending and cleared in `VIDINTCON1` bit 1; combiner
group 18, source 5, `EXYNOS5_IRQ_FIMD1_VSYNC`).

`SHD_VIDW_BUF_START` (+0x40a0 + 8 × window) reads the address being scanned, which makes it
measurable. Over the 240 frames:

- before each kick, the buffer it renders into was not the one being scanned: 0 of 240 were;
- right after the vertical sync that ended each wait, the shadow address was the new buffer:
  every flip was taken by the very next vertical sync, none waited for in vain;
- between two flips (234 intervals not next to a checked frame), exactly one vertical sync
  every time, 16681 µs (16681 to 16682): 59.9 frames a second, the panel's 59.94 Hz. A frame
  takes about 5.1 ms of the 16.7 (0.1 ms to build, 5.0 to render); the CPU sleeps the rest.

The checked frames (0, 1, 80, 239), into both buffers, pixel exact as before. Afterwards the
window is flipped back to the bootloader's framebuffer for the other tests.

## Two frames in flight

One frame at a time, the GPU waits while the CPU builds the next frame, and the next TA waits
for the last 3D pass. With two in flight, frame n + 1 is built and kicked while frame n
renders, so that its TA runs beside n's 3D pass. What a render uses while it is in flight
must then be its own:

- RT data: the target's two, taken in turn by `kick` (they always were). So at most two in
  flight: `RenderTarget::in_flight` (the pending count less `ui32CompleteCount`), and `kick`
  answers `Error::Busy` to a third.
- Render details: `kick` writes the 3D registers into the render details the command names;
  with one set, the next kick rewrote those of the render in flight. `SGXAddRenderTarget`
  makes three sets, each with its lock, and so does `create_target` now, used in turn.
- Status words: a pair for each frame in flight (the render word of n + 1 would overwrite
  n's before it is seen).
- Frame memory: `Memory::mark`/`release` is a stack, which two frames done in order but
  allocated interleaved do not fit. `sgx_mem::Arena`: a fixed block in each of some heaps
  (here 64 KiB general, 16 KiB PDS vertex, 8 KiB PDS pixel), handed out upwards and reset at
  once when its frame is done; one for each frame in flight. Nothing is mapped or unmapped a
  frame, so no BIF page table invalidation; the pages are cache consistent, so the system
  level cache keeps none of an earlier frame's words (an SLC invalidation with a render in
  flight could drop what its TA wrote to the parameter buffer); `INVAL_DATA` with each kick
  for the GPU's own caches.
- The parameter buffer holds both frames at once: the animation's context takes 4 MiB.

The test retires frame n − k (k frames in flight) before building frame n into the arena it
frees: waits for its render, checks it if it is a checked frame, flips to it if the run is
shown, resets its arena. Shown, three buffers are needed: frame n's buffer is the one frame
n − 3 used, off screen once the flip to n − 2 is taken, which retiring n − 2 waits for.

Measured, 240 frames a run (frames 1 and 239 of each checked, pixel exact; times without the
checks):

| Run | Frames/s | Between two renders' ends | Built in |
|---|---|---|---|
| one at a time, unshown | 206.9 | 4843 µs | 55 µs |
| two in flight, unshown | 223.7 | 4496 µs | 50 µs |
| the grid 16 times, one at a time | 178.8 | 5604 µs | 369 µs |
| the grid 16 times, two in flight | 201.5 | 4991 µs | 398 µs |
| shown, triple buffered, two in flight | 59.9 | 16681 µs | 50 µs |

Two in flight gain 8 % with one grid and 13 % with 16, where the TA has more to do (each
triangle binned again; the ISP's hidden surface removal keeps the pixel work as with one).
Already one at a time is faster than before (195.9): no pages mapped, unmapped and zeroed a
frame. Shown, every flip one vertical sync after the last, none into the buffer on screen;
at 5 ms a frame the second frame in flight is not needed there, it would be for frames
longer than a refresh.

## A predicate

The first program with control: a test writes a predicate, and an instruction predicated on
it runs only where it holds. `sgx_render::predicate_pixel_code`, after `phas`, with the colour
iterated as four floats (red, green in pa0, pa1; blue, alpha in pa2, pa3):

    vadd.skipinv.t<cond> _, p0, pa0, -pa2    ; red − blue (channel 0), not written; p0
    limm.skipinv pa0, #0                     ; black
    p0 limm.skipinv pa0, #0xffffffff         ; white where p0 holds
    mov o0, pa0                              ; the clear's, which ends the program

No temporaries and no secondaries; a flat and a Gouraud pixel program for each condition in
the program cache. The scenes (`predicate, red − blue ...`): a Gouraud triangle whose corners
have red − blue at 255, −255 and 0, so that it changes sign along a line through it, and a
flat one with red and blue both 0x60, where it is exactly zero. The reference rasteriser
gives white or black by the condition on the interpolated difference, not checking within
2/255 of zero (the iterator's rounding decides there).

Measured, each of the six conditions: 484454 of 484454 triangle pixels right, worst channel
error 0, every pixel outside the source's. So the conditions are what libusc's rewrite of
`setp` makes them (gt positive and not zero, ge positive or zero, eq zero, lt negative and
not zero, le negative or zero, ne not zero): the flat triangle's exact zero is taken by ge,
eq and le and by none of the others, and the sign split across the Gouraud one is right for
all six. A `vadd` with −b subtracts, and the predicated `limm` (long predicate, w1[11:9])
obeys p0.

A branch instead (`Predicate::branch`, `PREDICATE_BRANCH_CORE`): white, then `p0 br done`
over a `limm` of black, `done:` at the clear's `mov`. Each of the six conditions: 484454 of
484454 triangle pixels right, worst error 0. Within a task p0 differs from pixel to pixel
along the Gouraud triangle's zero line, so a predicated branch is taken per pixel (instance),
not for the task as a whole; `.allinst` and `.anyinst` (branches without a predicate) are not
measured.

With the 24 predicate programs in the program cache the animation, which runs none of them,
renders more slowly: 198.4 frames a second one at a time (5050 µs between renders' ends)
with them allocated before the vertex programs and the state emits, 203.6 (4923 µs) with
them after, against 207.0 (4843 µs) for the build without them, run again the same day; the
animation's own context, target and buffers are at the same addresses. Why is not known.

## Bitwise

`OwnPixel::Bitwise`, `BITWISE_PIXEL_CORE`: the seven bitwise instructions on the packed
colour (the clear's iterator), over the predicate scenes' triangles: red kept, green 0xff −
blue, blue 0xff where blue is 0x80 or more and 0 elsewhere (`shl` by 8 then `asr` by r2 = 16
spreads its top bit). 480355 of 480355 triangle pixels right, worst channel error 1 (the
Gouraud triangle not checked within 2 of blue 0x80).

Measured on the way, with programs of one instruction each:

- The packed colour as the iterator gives it is 0xaabbggrr, red in byte 0 as in the vertex
  colour; the framebuffer's word is 0x00rrggbb, so the PBE swaps red and blue. `shl pa0, pa0,
  #8` put red in green; `or pa0, pa0, #0xff` made red 0xff. The clear's `mov o0, pa0` hides
  the swap.
- Each shift takes the value from a and the count from b, by an immediate or a register:
  `shl` by 1, 4, 8, `shr`, `asr`, `rol` by 8, as expected; and, or, xor with an immediate
  and with `~`.
- With one primary and three temporaries, r2 is pa0: after `limm r2, #8`, `or pa0, pa0, r2`
  gave 8 and `shl pa0, pa0, r2` 8 << 8, at every pixel; r0 and r1 were not. The pixel's
  registers are primaries + temporaries rounded up to 4 (`pixel_dms`), 4 here; it is as if
  the temporaries began at an even register after the primaries (r0 at 2, r2 at 4, past the
  end, wrapping to pa0). The program now declares two primaries (pa1 unused). The colour
  transform's (4 + 4) and the modulated texture's (6 + 6) are even already.

The animation, which runs none of these programs, rendered 206.9 frames a second one at a
time with this program first in the cache's build (one primary), 198.8 with two: the rate
moves with the program cache by some 4 % either way (above), still not understood.

## Integer

Each instruction first on constants (`limm` into r0..r2, the result into pa0, read back at
three pixels; the program declared two primaries):

- `ima16 pa0, r0, r1, #0` with 0x00030002, 0x00050007: 0x000f000e, two 16-bit lanes.
  `iadd16`: 0x00080009; `isub16`: 0xfffefffb; `iaddu16` 0xffff + 1: 0 (no carry into the
  high lane); `iadd16` 0x7fff + 0x7fff: 0xfffe (no saturation); `imul16` and `imulu16`
  0xfffe × 7: 0xfff2 (the low 16 bits either way); `ima16 pa0, r0, #-1, #5`: 0x00020003 (the
  immediates in both lanes).
- `imae.u32` r0.lo × r1.lo + 0x10000000: 0x1000000e; r0.hi × r1.lo + 0xfff0.lo: 0x00010005
  (zero-extended), with `.s16` 5 (sign-extended); `.signed` 0xfffe × 3: 0xfffffffa, unsigned
  0x0002fffa; `.u32` with `#-1`: 14 (the immediate sign-extended); `.signed` with a.hi
  0xfffe: −2 × 5 = 0xfffffff6; `imae pa0, pa0.lo, #1, pa0.hi` on the colour: low half + high.

Then `OwnPixel::Integer`, `INTEGER_PIXEL_CORE` over the predicate scenes' triangles: red and
blue 0xff − each in the lanes of `isubu16` (against 0x00ff00ff), green 3 × (green >> 2) by
`imul16`, joined by `imae.u32` (a 32-bit add). 489980 of 489980 triangle pixels right, worst
channel error 1.

## The VDM reads past its stream

With 16 more programs of this kind in the cache (64 pixel programs in all), the first render
after `build` (the copy) took a BIF fault at 0x117da000 and every kick after it was Busy. It
was not the program count: 32 more pixel programs again (64 in all) ran clean. The copy's
scene is the last thing `build` packs into the general heap, and its VDM control stream (11
words: the secondary update, the dummy states, the terminate) is then the last thing mapped
there; 0x117da000 is the page after the one it ends in. The program cache takes no general
heap memory, so how that experiment moved the stream is not known (its scenes, probably).

Measured with the stream placed in its page by padding (the next page unmapped): at 0xfd0
(ending at 0xffc) and at 0xf80 (84 bytes left), a fault at the next page on the master BIF,
requestor 0x0008, type 1 (the VDM), then Busy; at 0xc00 (980 bytes left), none. So the VDM
reads more than 84 bytes past the terminate and less than about 1 KiB. `libGLESv2` writes its
streams into a circular buffer (`CBUF_CreateBuffer` adds no margin), so there is always mapped
memory after its streams.

`Scene::new` now allocates `VDM_READ_AHEAD` (512) bytes after every stream. Tested at the
worst case, with the stream and those 512 bytes ending 4 bytes before an unmapped page (0x117dddd0):
no fault, and every scene of the run pixel exact. The exact read-ahead (between 84 and 512
bytes) was not measured: each faulting run hangs the phone until it is restarted by hand.

## Packs

The probes (`gpu_render_test`'s `probes.rs`, `OwnPixel::Probe`, `Programs::add_probes`): a
pixel program of constants for each, `limm` into r0..r7 and the result into pa0, drawn as a
small flat triangle, 16 to a scene, and pa0 read back at one pixel (the framebuffer's bytes 0
and 2 swapped back, as the PBE swaps them). Every probe's instructions were checked word for
word against libusc first (`usse check`). 31 probes, two scenes, one run; with them the 45
scene checks of the run stayed pixel exact.

Measured (F32 constants as floats, results as words):

- F16 from F32: 1.0, −2.0 to 0xc0003c00, lane x the low half; lane y alone written leaves
  the low half (0x3c005555). Back, `vpckf32f16 r4.xy`: 1.0 into r4, −2.0 into r5; from lanes
  z, w, the pair's second register. `vpckf16f16 pa0.xy, r2, yxzw` swaps the halves.
- Float to integer rounds to the nearest, ties to even, and saturates: `vpcku8f32` 3.0, 300.0
  to 0x03, 0xff, and −3.0, 2.5 to 0, 2; `vpcks16f32` −3.0, 1.5 to 0xfffd, 2; `vpcku16f32`
  1000.0, 70000.0 to 0x03e8, 0xffff.
- Scaled: `vpcks8f32` −1.0, 1.0 to 0x81, 0x7f; `vpcko8f32` 0.0, 1.0 to 0x80, 0xff;
  `vpcku16f32` 0.5, 1.0 to 0x8000, 0xffff; `vpcks16f32` −1.0, 0.5 to 0x8001, 0x4000;
  `vpcku8f16` 0.5, 1.0 to 0x80, 0xff; `vpckf16u8` 0xff, 0x80 to F16 1.0, 0x3804 (128/255).
- Integer to float: `vpckf32u16` 0x03e8, 0x0003 (lanes x, y of one register) to 1000.0, 3.0;
  `vpckf32s16` 0xfffd to −3.0; `vpckf32s8.scale` 0x81 to −1.0; `vpckf32o8.scale` 0x80 to 0.0.
- Integer to integer saturates: `vpcku8u16` 0x0045, 0x0123 to 0x45, 0xff; `vpcku8s16` −5, 300
  to 0, 0xff; `vpcks16u8` 0xf0 to 0x00f0 in the low half alone. `vpcku8u8` by `yxyx` of
  0x44332211: 0x11221122.
- C10 is a signed 10-bit lane, 1.0 = 0xff: `vpckc10f32.scale` 1.0, 0.5 to 0x0ff, 0x080 at
  bits 0 and 10 (0x000200ff), −1.0 to 0x301; back, 0x0ff to 1.0 and 0x3ff to −1/255
  (0xbb808081), but 0x200, the least, to −2.0 exactly, not −512/255: the conversion is not
  a plain division there (a clamp to −2.0, or another scale at the ends; not measured
  further).

## Dual issue

23 more probes (54, four scenes, one run), each a pixel program with dual-issue pairs
through the internal registers: i0 loaded from r0..r3 (1.0, 2.0, 3.0, 0.5) by `vmov4.skipinv
i0, r0 + frcp r6, i1.x`, then one pair under test, its result moved to pa0. Every line
checked against libusc first; 52 came out as first expected, the other two are `frsq` and
`flog` a few ulp off. All 45 scene checks of the run still pixel exact.

- A pair's two operations read the internal registers as they were before it: `vmov4 i0,
  r4 + fmul r6, i0.x, i0.x` with r4 = 5.0 gives 1.0 (the old i0.x squared), not 25.0; `frcp
  r6, i0.y + vmov4 i0, r4` gives 0.5, the old y's reciprocal.
- The internal registers keep their values between instructions (two `limm`s between the
  pair that writes i0 and the one that reads it).
- A vector source from the unified store is four registers in F32 (`vmov4 i0, r0`: i0.z is
  r2, i0.w r3), two of halves with `.f16` (x the low half); the internal registers hold
  floats either way (written from halves, read back as F32 1.0 and 3.0). A vector written to
  the unified store is two registers, x and y (F32), or with `.f16` four halves in two
  registers: i0 (1, 2, 3, 0.5) to 0x40003c00, 0x38004200.
- The arithmetic: `frcp` 2.0 to 0.5, `fexp` 3.0 to 8.0, `fmad` 2 × 3 + 1, `fmul`, `fadd`
  exact; `fsubflr` 3.0, 0.5 to 3.0 (a − floor(b)); `frsq` 0.5 to 0x3fb504f1 (√2 is
  0x3fb504f3), `flog` 2.0 to 0x3f800002. `vdp4` of i0 with itself 14.25, with the second
  negated (GPI1's negate) −14.25; `vdp3` 14 (w left out); `vmul3`'s y 4.0.

## Perspective and culling (G3)

A vertex program of our own in the place of the mesh kind's (`sgx_render::VertexProgram`:
`phas`, a core, the clear's `emitvertex`/end; `Mesh::vertex`, `OwnVertex`, its uniforms
loaded by the vertex secondary update as the 2D transform's are). `gpu_render_test`'s cube
(`cube.rs`) compiles one on the host from text:

    let v = pa0: vec3;
    o0 = sa12: vec4 + sa0: vec4 * v.x + sa4: vec4 * v.y + sa8: vec4 * v.z;
    o4 = unpack(pa3: int);

a 4 × 4 matrix, its columns in sa0..sa15, to clip space in o0..o3 (6 `vmad`s, 4
temporaries), the colour to o4..o7. Nothing else changes: the output selects stay the clear's
0x08001800 (8 words: the position, 4, and the colour), MTE control 0x88000 with the viewport
over the whole screen. 16 uniforms in the vertex secondaries needed nothing in the primitive
block's DMS word (`dms_word5` takes the temporaries only).

Measured, one run: the cube (8 corners, 12 triangles, 36 indices; scaled 0.8, turned, 5 in
front of the eye, a 90 degree vertical field of view, depths 1 to 10, so w from 3.6 to 6.4),
against a reference that puts each corner through the same matrix in the same order of
roundings, divides by w and applies the viewport:

- **The MTE divides by w** and the depth it interpolates is z/w through the viewport's range,
  linear on screen: with the depth test (`LESS`, no culling), 141 485 of 141 485 cube pixels
  right, the rest the source's.
- **The iterators are perspective correct**: the colour the GPU writes is each corner's
  weight on screen over its w, normalised (worst channel error 1). Linear on screen, the
  same pixels would be right in 3250 of 141 485 (error up to 29): the check tells them apart.
  Nothing asks for it: the 0x0fc0a00f iterator does it whenever w differs.
- **Culling** (MTE control's low bits, `ValidateState`'s 0x88001 and 0x88002): drawn without
  the depth test, 1 drops the triangles whose corners go clockwise on the screen (the cube's
  back faces, wound counterclockwise from outside with y up: GL's default), 2 those going
  counterclockwise; each image pixel exact against the faces it keeps (149 796 and 149 375
  pixels, worst error 1), and wrong against the other (4 pixels right). `sgx_render::Cull`.

Every older scene and the 161 probes still right in the same run.

## Vertex layouts of our own (G3)

`PDSGenerateVertexShaderProgram` and `CalculateVertexDMSInfo` run under the emulator
(`tools/blob_emu.py` on `libGLESv2`) for wider vertices, more elements and more primaries:

- **One element of any size** is the same code with its size in words − 1 in the data:
  `vertices, 9, 40` for 40 bytes, `0x1f, 128` for 128. Code `0x67800072 0x2f0191a3
  0x030401f5 0xaf000000`.
- **More elements in one stream**: 16 data bytes each, *address + offset*, *(size in words −
  1) | register << 8*, the stride on the first only, 0; then the task control's 16. The code
  gets a DMA per element, `0x2f0191a3 + (4k << 16)` (the element's data offset in words),
  and the start names the task control's offset: `0x030001f5 | 4n << 16`. Three elements
  (12 bytes to pa0, 12 to pa3, 8 to pa6, stride 32):

      data  a000 00000002 00000020 0 | a00c 00000302 0 0 | a018 00000601 0 0 | T 0 0 0
      code  67800072 2f0191a3 2f0591a3 2f0991a3 030c01f5 af000000

- Two streams (not used yet): the second stream's own set-up, `0x67800272`, and its stride
  in the first element's fourth word: `a000 2 0c 0c | b000 302 0 0 | T`, code `67800072
  2f0191a3 67800272 2f0591a3 030811a5 af000000`.
- **The DMS word** for 6 to 32 primaries, 0 to 8 temporaries, 0 to 64 secondaries: the
  formula `dms_word5` had, with the primaries in place of the 6 (*R* = primaries +
  temporaries, 4 more where (*R* + 3) & 0xc is 0, `((4R + 15) >> 4) << 9`); the secondaries
  change nothing. Its low bits are the vertex PDS program's data size in 16-byte units.

Bare metal: `sgx_render::Layout` (the words, the stride, up to 16 `Element`s: offset, size,
register), for a mesh with a vertex program of its own. Measured with a lit cube: 24
vertices (4 a face), 8 words each: x, y, z, a NaN no element takes, the face's normal, the
colour; the normal and colour to pa0..pa3, the position to pa4..pa6 (neither where nor in the
order the vertex has them). Its vertex program (compiled from text, 20 instructions, 33
uniforms): the position through the matrix, the normal through the cube's rotation, its `dot`
with the light at least 0 plus an ambient 0.25, times the colour. Depth test, the clockwise
culled: 149 796 of 149 796 pixels right against the reference lighting each vertex the same
way and interpolating perspective correct (worst channel error 1); not lit, none would be
(error up to 152).

## Varyings and pixel programs of our own (G3)

How GLES2 links varyings (`LinkVertexFragmentPrograms`, decompiled): each is a texture
coordinate, 0 up to 9. Its dimensions go in the texture coordinate selects at bit 3*n*: 1
for 2, 3 for 3 (5 when the fragment shader swizzles S to T), 7 for 4 (no 1-dimensional
ones); its precision bit *n* set below high precision; the vertex is 4 + their dimensions
words (`ui32OutputSelects` = words << 24 | 0x1000, 0x1100 with a point size). The iterators
(`SetupUSEFragmentShader`): position << 12 | 0x0100000f | (dimensions − 1) << 22, then
0x0c000000; the layer size is the shader patcher's `uDataSize` − 1 (`WritePDSPixelShaderProgram`).

`PDSGeneratePixelShaderProgram` under the emulator, with every iterator's TAG layer
0xffffffff (no texture load; with 0 each iterator also issues a texture load): the data,
the task control, 6, 0, then the iterators a word each from word 3, padded to 16 bytes; the
code `0x070001b5`, a DOUTI an iterator, `0xaf000000`. DOUTI *k* is `0x07000002 | layer << 4
| (4(3 + k) + k % 4) << 8 | 4⌊(k + 5) / 4⌋ << 16` (1 to 10 iterators checked; the one and
two iterator programs `sgx_render` had are its *k* = 0, 1).

Measured: a vertex program writing nine constants (0.1 … 0.9) as varyings of 3, 2 and 4
floats, and pixel programs packing three of pa0..pa11 each, read back. With the layer size
2 (3 registers) the 3-float varying gave 0.1, 0.2 and the next started at pa2 (its third
float lost, though the vertex held it: the next ones were right); with 3, it gave 0.1, 0.2,
0.3, 1.0 and the 2-float one followed at pa4, the 4-float one at pa6. The iterator's
dimension field 3 or 4 made no difference. So a 3-float varying takes 4 registers, w 1.0.

Bare metal: `sgx_render::PixelShader` (a compiled core between `phas` and `mov o0, pa0`,
and its varyings' dimensions; the PDS program made once, `iteration_pds`) and per draw
`OwnPixelProgram` (the textures' TAG states in sa0, sa4, … then the uniforms, one DMA burst
as the other uniforms). A mesh with one gets the linked selects from it. Measured with a
textured cube: its vertex program (31 instructions) writes the lit colour (3 floats), the
texture coordinates (2) and the face's normal as a colour (4); its pixel program (10
instructions) samples the source at the coordinates, times the lit colour, plus the normal's
colour times a pixel uniform: 135 966 of 135 966 pixels right (worst channel error 1), the
texture perspective correct; without the texel, 353 would be.

## Clipping (G3)

Measured: the GPU clips by itself, with the MTE state as `sgx_render` already sets it
(control 0x88000 | the cull bits, the viewport's scale and offset); nothing more was
needed. `gpu_render_test`'s cube module checks three meshes against a model that clips in
clip space as GL defines it (Sutherland and Hodgman against z ≥ −w and z ≤ w, every
attribute linear in clip space, each polygon left a fan), and against one that does not:

- A floor (y = −1) from 5 behind the eye to 60 in front, through both planes, corners with
  w < 0, no depth test: 924 479 of 924 479 pixels right (worst channel error 1); not clipped
  at the far plane, 80 227 would be wrong (the band near the horizon past depth 10).
- The cube 2.2 in front of the eye, its nearest corners (0.8) before the near plane (1),
  depth test: 809 951 of 809 951 right (worst error 2); not clipped, 50 551 wrong.
- A triangle whose corners lie thousands of pixels past every edge of the screen (w 3 to
  8): the whole screen, 2 073 600 pixels, right (worst error 1), perspective correct; the
  linear model gets none. So the guard band or the clipper keeps the edges exact this far
  out.

What GLES2 sets beyond that (`ui32MTEControl`'s clip plane enables for user planes, the
guard band registers) is not needed for these and not explored.

## Blending (G3)

The SGX has no blending unit. `libGLESv2` (`SetupUSEFragmentShader`, decompiled) has the
shader patcher leave the result in a primary attribute rather than o0
(`PVRUniPatchSetOutputLocation`), then adds the blend's code (`CreateFBBlendUSECode`). o0 holds
the tile's colour as the program starts: what the background object or the pixels drawn
before left there. The code is one `sop2` (opcode 0x10) for every factor but the constant
colour's (those take four `sopwm`s and the constant in the secondaries), the end flag
(w1[18]) set on it. Its words:

- w0: the colour's operation at w0[19:18] and alpha's at w0[17:16] (`aui32SOP2ColBlendOp`,
  `AlphaBlendOp` by equation: add 0, subtract 1, min 2, max 3); source slot 1 the result
  (bank 2, primary, w0[31:30], its number at w0[13:7]), slot 2 o0 (bank 1 at w0[29:28]);
  w0[14] when alpha's subtraction goes the other way from the colour's. A reverse subtract
  swaps the slots (o0 first) and flips the factors (`aui32SOP2FlipSel`: source and
  destination traded).
- w1: 0x80800000 (the opcode, skip invalid), the destination o0 (bank 1 at w1[1:0]), the
  factors (`aui32SOP2ColSrc1Sel` and so on): the source's colour factor at w1[8:6], the
  destination's at w1[5:3], alpha's at w1[21:20] and w1[10:9] (zero, the source's colour, the
  destination's, the source's alpha, the destination's, the saturated alpha), one minus
  each with w1[24], w1[15], w1[11], w1[2].

Over (`GL_SRC_ALPHA`, `GL_ONE_MINUS_SRC_ALPHA`) from pa0 is `0x90000000 0x809482dd`. The
GL state as `libGLESv2` numbers it: factors 0 zero, 1 one, 2/3 (one minus) the source's
colour, 4/5 its alpha, 6/7 the destination's alpha, 8/9 its colour, 10 the saturated alpha,
11–14 the constant's; equations 1 add, 2 subtract, 3 reverse subtract, 4 min, 5 max (min and
max make every factor 1). Without alpha bits in the framebuffer (XRGB8888 here) the
destination's alpha is 1: `ReplaceDestinationAlpha` turns 6 into 1 and 7 into 0.

ISP A (`ValidateState`, `GetFBBlendType`): pass type 1 (translucent, 0x02000000 at bits
25–27) where a destination factor is not zero or a source factor reads the destination;
0x00200000 (no colour) where the blend keeps the destination (0 and 1, added).

Bare metal: `sgx_render::Blend` (the equations and factors; `Blend::OVER`, `Blend::func`,
`equation`) and `PixelShader::blended`, whose last instruction is the blend's `sop2` in
place of `mov o0, pa0`; a mesh with it gets the pass type. Measured (`gpu_render_test`'s
`blend.rs`): the perspective cube (opaque, depth tested), then eleven rectangles without the
depth test, a varying colour packed into pa0 by a one-instruction program, each blended its
way, overlapping the cube, the source and one another: a black scrim over everything
(alpha 96), an alpha going 0 to 255 across, screen (1 − destination colour, 1), add,
multiply (destination colour, 0), subtract, reverse subtract, min, max, red over the cube
(alpha 192) and separate factors (the source colour, 1 − it; alpha 1, 0). Against GL's
blending in floats, layer after layer into bytes, over the cube's model: 1 965 920 of
1 965 920 pixels right, 1 964 435 exact, the rest off by 1 (where a product lands near a
half); every layer in drawing order. Drawn opaque, 225 184 would be right.

## Textures (G3)

A texture is four TAG words in the pixel program's secondary attributes (sa0..sa3 for the
first), which `libGLESv2` builds from the texture's format and size (`IsTextureConsistent`),
its parameters (`TexParameterfv`) and the state at draw time (`SetupTextureState`); the
shader patcher then sets the parts that depend on what the program wants back
(`SetDefaultTextureControlWords`, `DecideFinalTextureFormats`). All decompiled:

- Word 0: the wrap modes, S at bits 6–8 and T at bits 3–5 (repeat 0, mirrored repeat 1,
  clamp to edge 2); the mag filter (linear 0x1000), the min filter (linear 0x400), the mip
  filter (none 0x1e0000, the nearest level 0x180000, linear between levels 0x180200);
  0x07e00000 (`SetupTextureState`: 0x3f << 21). A strided texture puts its stride (in words,
  less one) where the min and mip filter bits are (0xe00, 0x07fe0000 and 6), so it is
  sampled from level 0 by the nearest texel when minified.
- Word 1: the layout (twiddled 0, strided 0xc0000000; not a power of two 0x80000000 or, with
  mipmaps, 0x60000000; a cube map 0x40000000), the chunk format at bits 24–28
  (`asSGXPixelFormat`'s TAG words: 8888 0x0c, RGB565 0x05, ARGB1555 0x04, ARGB4444 0x02,
  L8A8 0x07, L8/A8 0), (width − 1) << 12, height − 1.
- Word 2: the address. Every mip level follows the one before (`GetMipMapOffset`), down to
  1 × 1; the TAG is not given a level count.
- Word 3: 0x2000 (`SetupTextureState`) and the swizzle at bits 28–30, which orders the
  channels of the sampled word (byte 0 red): 0 for bytes red, green, blue, alpha in memory,
  1 for a word 0xAARRGGBB and the 16-bit formats (alpha high), 5 for XRGB8888 (alpha 1).

Twiddled is Morton order with the v bit below the u bit at each level, the longer side's
bits alone once the shorter's run out (`getTwiddledAddress`).

Bare metal: `sgx_render::Texture` (address, size, `TexelFormat`, `TexelLayout`, the
filters and wrap modes) and its `tag_words`; `twiddled`, `level_offset` to lay texels out.
`OwnPixelProgram::textures` takes them; the background object's strided XRGB8888 source is
`Texture::surface`.

Measured (`gpu_render_test`'s `texture.rs`): rectangles whose pixel program is one sample
written out as it comes back (`pa0 = sample(pa0: vec2, 0);`), so the check sees the TAG's
word; textures of a hash colour a texel. A sample gives four bytes for every format: 16-bit
texels widened by repeating each channel's high bits (5 bits `abcde` to `abcdeabc`; 1-bit
alpha to 0 or 255). RGBA8888, BGRA8888 and RGB565 at 64 × 64, ARGB1555 and ARGB4444 at
32 × 32, all twiddled, 64 × 16 twiddled, 50 × 30 strided (lines 256 bytes apart), and an
8 × 8 texture under repeat, mirrored repeat and clamp from −1.25 to 2.25: texel exact.

The filters, fitted to a dump and then checked everywhere: bilinear takes the weights in
64ths of a texel, truncated; it blends each line's two texels, `(a(64 − w) + bw + 32) >> 6`,
then the two lines the same way (8 × 8 magnified 64 times: 260 100 of 260 100 exact; GL's
blend in floats misses by up to 4). Between mip levels the same blend by 64ths of the level
of detail's fraction, the 64th below give or take one: the TAG takes the level from the
coordinates' differences across the 2 × 2 pixels. A 128 × 128 texture with a colour a level,
drawn at 128 to 8 pixels by the nearest level and at fourteen sizes trilinear: exact. In all,
1 253 256 of 1 253 256 pixels exact.

That difference across the 2 × 2 pixels needs all four: a `smp2d` with `.skipinv` (as the
compiler emitted it) hung the render as soon as a texture had a mip filter, after some tiles
(no BIF fault). Without it, every instance samples, outside the triangle too. The compiler
now drops `.skipinv` from every instruction up to its last sample, as the coordinates must
be right in those instances too.

## A small API, and an application on it (G3)

`drivers::gpu` puts what `gpu_render_test` does by hand behind a few calls, the way a GL
application sees it:

- `Gpu::start(blobs, pixel event, region, size)`: VPLL, clocks, the power domain, init script
  part 1, reset; the GPU's memory and page tables, the microkernel, a render context (4 MiB
  parameter buffer), the program cache; the GPU's interrupt registered, the microkernel started
  (24 ms).
- `Gpu::program(vertex, pixel, varyings, blend)`: a `VertexProgram` and a `PixelShader` that go
  together (`Code`: a core compiled on the host and its temporaries). `Gpu::vertices`,
  `Gpu::indices`: `sgx_render::VertexBuffer` and `IndexBuffer`, in GPU memory once.
  `Gpu::texture(width, height, Sampling, texel)`: RGBA8888, twiddled, every mip level made
  from the one above (the rounded mean of four) when there is a mip filter.
- `Display::new(gpu, window, framebuffer, background)`: a render target of the screen, the
  bootloader's framebuffer and two back buffers, an output for each with the background
  texture under every frame (`Output::with_background`: the background object samples any
  `Texture` over the whole target, texture coordinates 0 to 1, so a 2 × 2 texture clamped and
  bilinear is a gradient), an arena for each of two frames in flight; FIMD1's frame interrupt.
- `Frame` (up to 16 `Draw`s: program, layout, vertex and index buffers, vertex uniforms,
  textures, pixel uniforms, `State`: viewport, depth test, culling) and `Display::present`:
  with two frames in flight it waits for the older, flips to it at the vertical sync and takes
  its arena back, then builds the frame's scene and kicks it. `Display::finish` shows the rest.
- `Matrix` (columns, as the vertex programs read them) and `sin_cos`.

`sgx_render` gained what this needed: `Mesh::buffers` (vertices and indices already in GPU
memory: nothing of them copied into a frame, the index bound checked once against the vertex
count) and `Output::with_background`.

`gpu_cube`, an application of its own on it: a cube of 24 vertices (position, normal, texture
coordinates; 8 words each) and 36 indices, its vertex program (18 instructions) lighting each
vertex (diffuse and ambient, the model's turn in the uniforms) into one varying of 3 floats
(u, v, light), its pixel program (8 instructions) a trilinear sample of a 128 × 128 tiled
texture (8 levels) times the light. A frame is one draw with 33 uniforms. Measured, three runs
of 600 frames: 59.9 frames a second, 597 to 599 of each 600 flips one vertical sync apart
(the one other 2 apart: most likely the report printed over the UART, about 35 ms, not
checked), none late or missed, no frame rendered into the buffer on screen; a frame built in
16 µs (the grid animation, which copies its vertices into every frame, took 53 to 58). The
frame on screen after the first run: the background's top and bottom lines its two colours
exactly, the cube 346 689 pixels around the middle of the screen. `gpu_render_test`
unchanged: every check as before.

## A UI runtime: `sgx_ui` (feature `heap`)

ferrite-ui-xxl's GPU player draws its frames through `drivers::sgx_ui`, the shape of the Mali
runtime it was written for (`Gpu::shaders`, `set_target`, `frame(area, clear)`, `mesh()` /
`draw()` / `texture_at()`, `start()`): `Gpu::start_with` with page-table pages of the caller's
(all of DRAM is mapped into the general heap, so a target or a texture anywhere in DRAM is
reached at `dram + (pa - DRAM_BASE)`; the GPU's own region must be in DRAM's first GiB, which
the uncached view covers). A frame is one render of the whole area (`PARTIAL` false); draws
past `MAX_MESHES` (64) go as further renders whose background object loads the target as
BGRA8888, its alpha with it. Measured on the S4:

- The viewport is moved half a pixel up and left (`x`, `y` = −0.5): the SGX takes a pixel at
  its top left corner where GL takes its centre. Without it, texel coordinates across a
  1280-texel line came out one to two texels short.
- The clear colour is a 32 × 32 texture, lines 128 bytes apart: with 8 × 8, lines 32 bytes
  apart, the background object read rows of zeroes on some tiles (black lines, one pixel high).
- A target keeps alpha: the PBE's format word is the same for ARGB and XRGB8888 and it writes
  all four bytes, and a blend that reads no destination alpha (premultiplied over, destination
  in) computes the alpha from what the tile holds. Loaded as XRGB8888 by a second render, it
  was lost (alpha 1); loaded as BGRA8888, layers and clips' pictures drawn later with their
  alpha match ferrite-ui-xxl's software player (a still scene of both: 3 of 2 million pixels
  off by more than 8).
- A cached target must have no dirty line when the GPU draws into it: one written back later
  lands over the GPU's pixels (black runs of 16 pixels, a cache line).

### Partial renders (`Scene::skip_empty`, `sgx_ui::Frame::only`)

Without `ISPIPFMisc` 0x100 the ISP renders only the tiles something was binned to: the rest of
the target is left as it is, not even the background object drawn there. Measured (a 256 ×
256 target the CPU filled with a marker, one quad, the map of tiles read back): a quad over
tiles 5..6 × 5..6 rendered the 2 × 2 tiles around it and left the other 252 untouched; one
over 2..12 × 4..9 rendered 0..12 × 2..10. The TA bins by blocks of 2 × 2 tiles (32 pixels),
by where a primitive is after the viewport's half pixel: a quad whose side lies on a block's
edge reaches the block before it.

The TA's region clip (GL's scissor: the MTE state header's bit 7, two words after the PDS
words) drew nothing at all with every pair of words tried (zeros, all ones, sides in the low
or high halves, in tiles or pixels, modes 0x4, 0x8, 0xC at the top of either word): the place
or the enable is something else, not found. So `sgx_ui` leaves keeping to the blocks to its
caller: ferrite-ui-xxl's player cuts its triangles to the box of blocks that changed (from
half a pixel into the first, less than half a pixel into the next) and draws the box with
the clear colour first, so that every block of it renders. A square sliding across a still
screen: 178 tiles a frame of 8160, the GPU 1.1 ms a frame instead of 4.2; the screen after
it, and Settings after a fling, the same as the software player's.
