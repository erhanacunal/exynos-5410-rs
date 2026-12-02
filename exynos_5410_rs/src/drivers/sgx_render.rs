//! A render on the SGX544MP3: a TA kick and the 3D pass after it, built by hand the way the
//! stock userspace driver builds them (`libsrv_um.so` and `libGLESv2_POWERVR_SGX544_115.so`;
//! `docs/gpu-render.md` has every offset and value, and where each comes from).
//!
//! - [`create_context`]: `SGXCreateRenderContext` with a per-context parameter buffer
//!   (`CreatePerContextPB`): the HW render context the microkernel is kicked with, its TA CCB,
//!   the parameter memory and its free list (the EVM page table).
//! - [`create_target`]: `SGXAddRenderTarget` / `SetupRTDataSet` for one surface: macro tiles,
//!   region headers, tail pointers, the HW RT data set, the render details, the background
//!   object's vertices.
//! - [`Programs`]: the program cache, every program that is the same for any scene, put in GPU
//!   memory once.
//! - [`Output`]: where scenes render, as `libGLESv2`'s `OutputTerminateState`,
//!   `SetupPixelEventProgram` and `SetupBGObject` make it: the end-of-tile pixel event that
//!   writes each tile to the destination through the PBE, the background object's pixel
//!   program, which takes each pixel from a source surface through the TAG (texture unit), and
//!   the terminate (secondary attribute update, dummy state, terminate). So the 3D pass copies
//!   the source to the destination, under the meshes.
//! - [`Scene`]: a frame, the VDM control stream that draws its meshes, and what only it has
//!   (vertices, indices, uniforms, states), best from a [`Packed`].
//! - [`kick`]: `SGXKickTA` and `SGXDoKickKM`: an `SGXMKIF_CMDTA` in the TA CCB, and
//!   `SGXMKIF_CMD_TA` in the kernel CCB.
//! - [`wait`]: a status word awaited asleep in `wfi`, woken by the GPU's interrupt.
//! - [`destroy_target`], [`destroy_context`]: `SGXMKIF_CMD_CLEANUP`, after which their memory
//!   may be handed back ([`Memory::release`]); a scene a frame is built the same way, in memory
//!   marked before it and released after its render.
//!
//! Every buffer comes from a [`Memory`] shared with the microkernel ([`sgx_uk`](super::sgx_uk)),
//! in the heaps the stock driver puts it in, so that there is one page directory for both.

use core::cell::Cell;

use super::sgx_mem::{self, Allocator, Buffer, Memory, Packed};
use super::sgx_mmu::{
    GENERAL_HEAP, KERNEL_DATA_HEAP, PARAMETERS_HEAP, PDS_PIXEL_HEAP, PDS_VERTEX_HEAP, PIXEL_USSE_HEAP, SYNC_HEAP,
    TA_DATA_HEAP, VERTEX_USSE_HEAP,
};
use super::sgx_uk::{Cleanup, CleanupError, Command, Microkernel, SubmitError};
use exynos_5410_usse as usse;

/// What can go wrong building or kicking a render.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Allocating or mapping GPU memory.
    Memory(sgx_mem::Error),
    /// The kernel CCB is full.
    Submit(SubmitError),
    /// The TA CCB has no room for the command.
    TaCcbFull,
    /// The pixel event program template (`g_pui32PDSPixelEvent`) has the wrong size.
    Template,
    /// A surface larger than this code handles (2048 pixels either way; no 4K render).
    Size,
    /// More meshes in a scene than [`MAX_MESHES`].
    TooManyMeshes,
    /// The target has [`RT_DATA`] renders in flight already: wait for the oldest first
    /// ([`RenderTarget::in_flight`]).
    Busy,
    /// A mesh whose indices are not whole triangles, are none or more than [`MAX_INDICES`], or
    /// name a vertex it does not have.
    Indices,
    /// A probe's code does not assemble, is too long, or there are more than [`MAX_PROBES`].
    Probe,
    /// A vertex program of our own longer than [`VERTEX_INSTRUCTIONS`], or with more
    /// uniforms than [`MAX_UNIFORMS`], or on a mesh that also has a [`Mesh::transform`]; a
    /// [`Layout`] without a vertex program of our own, or one [`Layout::check`] refuses.
    Vertex,
    /// A pixel program of our own longer than [`PIXEL_INSTRUCTIONS`], with no varyings or
    /// more than [`MAX_VARYINGS`], one not of 2 to 4 dimensions; drawn without a vertex
    /// program of our own, or with more uniforms and texture states than [`MAX_UNIFORMS`]; or
    /// blended with [`Factor::SrcAlphaSaturate`] as a destination factor (GL refuses it too).
    Pixel,
}

impl From<sgx_mem::Error> for Error {
    fn from(error: sgx_mem::Error) -> Self {
        Error::Memory(error)
    }
}

impl From<SubmitError> for Error {
    fn from(error: SubmitError) -> Self {
        Error::Submit(error)
    }
}

/// 1.0 as an IEEE single.
const ONE: u32 = 0x3F80_0000;

/// `SetUSEExecutionAddress`: USSE code at `address`, reached through code base register
/// `index` whose segment starts at `heap`: the register (plus the 8 MiB segment) in bits 3:0,
/// the offset in 8-byte units from bit 4.
fn use_address(address: u32, heap: u32, index: u32) -> u32 {
    let offset = address - heap;
    (((offset >> 23) + index) & 0xF) | (((offset & 0x7F_FFFF) >> 3) << 4)
}

/// Pixel code: `USE_CODE_BASE_0`, the pixel shader heap.
fn pixel_code(code: &Buffer) -> u32 {
    use_address(code.va, PIXEL_USSE_HEAP, 0)
}

/// Vertex code: `USE_CODE_BASE_10`, the vertex shader heap.
fn vertex_code(code: &Buffer) -> u32 {
    use_address(code.va, VERTEX_USSE_HEAP, 10)
}

/// `BuildLIMM`: USSE load-immediate of `value` into register `reg` (the bank the PBE emit
/// reads its state from).
fn limm(reg: u32, value: u32) -> [u32; 2] {
    [(value & 0x1F_FFFF) | reg << 21, 0xFCA0_0000 | ((value >> 21) & 0x1F) << 4 | (value >> 26) << 12]
}

/// The USSE `phas` instruction a pixel program starts with (`BuildPHASLastPhase`).
const PHAS: [u32; 2] = [0x0000_0000, 0xFA44_0700];
/// A program that does nothing and ends (`phas` with the end flag): the dummy programs and
/// the PT-off program.
const NOP_END: [u32; 2] = [0x0000_0000, 0xFA4C_0700];

// ---------------------------------------------------------------------------------------
// The render context and its parameter buffer
// ---------------------------------------------------------------------------------------

/// The parameter buffer's size when the client asks for none smaller (`CreatePerContextPB`'s
/// minimum): 256 KiB, plus 0x22000 bytes the driver adds.
pub const PB_SIZE: u32 = 0x4_0000;
const PB_EXTRA: u32 = 0x2_2000;
/// The TA CCB: 64 KiB of commands, and room for a command to run past its end.
const TA_CCB_SIZE: u32 = 0x1_0000;
const TA_CCB_OVERRUN: u32 = 0x688;
/// `ui32MaxSACount` as `libIMGegl` asks for it.
const MAX_SA_COUNT: u32 = 0x200;

/// A render context: what `SGXCreateRenderContext` and the kernel's
/// `SGXRegisterHWRenderContextKM` make.
pub struct RenderContext {
    /// `SGXMKIF_HWRENDERCONTEXT` (0x5c bytes): what a TA command names.
    pub hw: Buffer,
    /// The TA CCB, its commands.
    pub ta_ccb: Buffer,
    /// The TA CCB's write (+0) and read (+4) offsets.
    pub ta_ccb_ctl: Buffer,
    /// `SGXMKIF_HWPBDESC`.
    pub pb_desc: Buffer,
    /// The parameter memory.
    pub parameters: Buffer,
    /// The EVM page table: the parameter memory's pages as a linked list.
    pub evm: Buffer,
    /// Pages of parameter memory.
    pub pb_pages: u32,
}

/// `SGXCreateRenderContext` with a per-context parameter buffer of `pb_size` bytes (at least
/// [`PB_SIZE`]), for the page directory at `directory` (`ui32PDDevPAddr`, which the kernel
/// writes in).
pub fn create_context(memory: &mut Memory, pb_size: u32) -> Result<RenderContext, Error> {
    let directory = memory.mmu().directory_address();

    // CreatePerContextPB: descriptor, block, the memory, the EVM page table.
    let desc = memory.alloc(KERNEL_DATA_HEAP, 0x3C, 0x20, sgx_mem::CONSISTENT)?;
    let block = memory.alloc(KERNEL_DATA_HEAP, 0x10, 4, sgx_mem::CONSISTENT)?;
    let size = pb_size.max(PB_SIZE).next_multiple_of(0x1000) + PB_EXTRA;
    let parameters = memory.alloc(PARAMETERS_HEAP, size, 0x1000, sgx_mem::PLAIN)?;
    let pages = size >> 12;
    let head = ((parameters.va - PARAMETERS_HEAP) >> 12) & 0xFFFF;
    let tail = head + pages - 1;
    block.write(0x00, pages); // ui32PageCount
    block.write(0x04, head | tail << 16); // ui16Head, ui16Tail
    block.write(0x08, desc.va); // sParentHWPBDescDevVAddr
    block.write(0x0C, 0); // sNextHWPBBlockDevVAddr
    desc.write(0x38, block.va); // sListPBBlockDevVAddr

    // One entry per page of the 256 MiB heap: next | prev << 16, by page index.
    let evm = memory.alloc(PARAMETERS_HEAP, 0x4_0000, 0x10, sgx_mem::PLAIN)?;
    let mut prev = 0xFFFF;
    for page in head..=tail {
        evm.write(page * 4, ((page + 1) & 0xFFFF) | prev << 16);
        prev = page;
    }
    evm.write(tail * 4, (evm.read(tail * 4) & 0xFFFF_0000) | 0xFFFF);

    let ht = tail << 16 | head;
    let prev_initial = (tail - 1) << 16;
    let ta_threshold = pages + 0x10;
    let zls_threshold = (pages - 0x22) & 0xF_FFFF;
    let lowest = ta_threshold.min(zls_threshold);
    desc.write(0x00, 0); // ui32PBFlags
    desc.write(0x04, pages); // ui32NumPages
    desc.write(0x08, ht); // ui32FreeListInitialHT
    desc.write(0x0C, prev_initial); // ui32FreeListInitialPrev
    desc.write(0x18, ht); // ui32FreeListHT
    desc.write(0x1C, prev_initial); // ui32FreeListPrev
    desc.write(0x10, evm.va); // sEVMPageTableDevVAddr
    desc.write(0x28, ta_threshold); // ui32TAThreshold
    desc.write(0x2C, zls_threshold); // ui32ZLSThreshold
    desc.write(0x30, zls_threshold); // ui32GlobalThreshold
    desc.write(0x34, lowest.saturating_sub(0x100)); // ui32PDSThreshold

    // The TA CCB and its control.
    let ta_ccb = memory.alloc(KERNEL_DATA_HEAP, TA_CCB_SIZE + TA_CCB_OVERRUN, 0x1000, sgx_mem::KERNEL)?;
    let ta_ccb_ctl = memory.alloc(KERNEL_DATA_HEAP, 8, 0x20, sgx_mem::KERNEL)?;

    // The context's own buffers: VDM snapshots (master, three cores), MTE state flush,
    // secondary attribute save.
    let master_snapshot = memory.alloc(GENERAL_HEAP, 0x1F0, 0x10, sgx_mem::PLAIN)?;
    let mut snapshots = [master_snapshot; 3];
    for snapshot in &mut snapshots {
        *snapshot = memory.alloc(GENERAL_HEAP, 0x1F0, 0x10, sgx_mem::PLAIN)?;
    }
    let mte_flush = memory.alloc(GENERAL_HEAP, 0x64, 0x10, sgx_mem::PLAIN)?;
    let sa_size = ((MAX_SA_COUNT + 0x10) & !0xF) * 4;
    let sa = memory.alloc(GENERAL_HEAP, sa_size, 1, sgx_mem::PLAIN)?;

    // The HW render context, as the client fills it and the kernel copies it in.
    let hw = memory.alloc(KERNEL_DATA_HEAP, 0x5C, 0x20, sgx_mem::KERNEL)?;
    hw.write(0x00, 0x21); // sCommon.ui32Flags: 1, 0x20 per-context PB
    hw.write(0x04, 1); // sCommon.ui32Priority
    hw.write(0x08, directory); // sCommon.ui32PDDevPAddr (the kernel's)
    hw.write(0x0C, ta_ccb.va); // sTACCBBaseDevAddr
    hw.write(0x10, ta_ccb_ctl.va); // sTACCBCtlDevAddr
    hw.write(0x14, 0); // ui32TACount
    hw.write(0x18, desc.va); // sHWPBDescDevVAddr
    hw.write(0x1C, master_snapshot.va >> 4); // sMasterVDMSnapShotBufferDevAddr
    for (i, snapshot) in snapshots.iter().enumerate() {
        hw.write(0x20 + 4 * i as u32, snapshot.va >> 4); // sVDMSnapShotBufferDevAddr[i]
    }
    hw.write(0x2C, mte_flush.va & !0xF); // sMTEStateFlushDevAddr
    hw.write(0x30, sa.va); // sSABufferDevAddr
    hw.write(0x34, sa_size / 3); // ui32SABufferStride
    hw.write(0x58, 0); // ui32PID

    Ok(RenderContext { hw, ta_ccb, ta_ccb_ctl, pb_desc: desc, parameters, evm, pb_pages: pages })
}

// ---------------------------------------------------------------------------------------
// The render target
// ---------------------------------------------------------------------------------------

/// RT data in a set: `ui32RendersPerFrame` (1) × 2, used in turn.
pub const RT_DATA: usize = 2;
/// Render details a target has, used in turn (`SGXAddRenderTarget` makes 3 sets, each with its
/// lock and device sync list).
pub const RENDER_DETAILS: usize = 3;
/// `SGXMKIF_HWRTDATA`.
const HWRTDATA_SIZE: u32 = 0x74;

/// How a surface is cut into macro tiles of 32×32-pixel tiles (`SGXAddRenderTarget`, mode 0:
/// 2×2 macro tiles, no MSAA).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tiling {
    /// `ui32MTileNumber`.
    pub mtile_number: u32,
    /// `ui32MTileX1..3` (all equal in mode 0): tiles per macro tile across.
    pub mtile_x: u32,
    /// `ui32MTileY1..3`: tiles per macro tile down.
    pub mtile_y: u32,
    /// `ui32MTileStride`: tiles per macro tile.
    pub mtile_stride: u32,
    /// `ui32ScreenXMax` / `YMax`: the last tile.
    pub screen_x_max: u32,
    /// See [`Tiling::screen_x_max`].
    pub screen_y_max: u32,
    /// Macro tiles per side (2).
    pub macro_tiles: u32,
}

impl Tiling {
    /// Mode 0 (the stock driver's for any surface, `MTModePixelThreshold` being 0xffffffff by
    /// default).
    pub fn new(width: u32, height: u32) -> Self {
        let tiles_x = (width + 31) >> 5;
        let tiles_y = (height + 31) >> 5;
        let mtile_x = ((tiles_x + 1) >> 1).next_multiple_of(4);
        let mtile_y = ((tiles_y + 1) >> 1).next_multiple_of(4);
        Tiling {
            mtile_number: 0,
            mtile_x,
            mtile_y,
            mtile_stride: mtile_x * mtile_y,
            screen_x_max: tiles_x - 1,
            screen_y_max: tiles_y - 1,
            macro_tiles: 2,
        }
    }

    /// `TEMTile1` / `ISPMTile1`.
    pub fn mtile1(&self) -> u32 {
        self.mtile_number << 31 | self.mtile_x << 22 | self.mtile_x << 12 | self.mtile_x
    }

    /// `TEMTile2` / `ISPMTile2`.
    pub fn mtile2(&self) -> u32 {
        self.mtile_y << 22 | self.mtile_y << 12 | self.mtile_y
    }

    /// `ui32MTileWidth`: tiles across all macro tiles.
    fn width(&self) -> u32 {
        self.macro_tiles * self.mtile_x
    }

    /// The last region LUT entry of macro tile (`mx`, `my`): the byte offset of its last
    /// on-screen tile's region header, bit 0 set when the macro tile is on screen at all.
    fn last_region(&self, mx: u32, my: u32) -> u32 {
        let (tx, ty, m) = (self.mtile_x, self.mtile_y, self.macro_tiles);
        let last_x = (mx * tx + tx - 1).min(self.screen_x_max);
        let last_y = (my * ty + ty - 1).min(self.screen_y_max);
        let (mtx, lx) = (last_x / tx, last_x % tx);
        let (mty, ly) = (last_y / ty, last_y % ty);
        let entry = 12 * (tx * (ty * (mty + m * mtx) + (ly & !3)) + (lx & 3) + (lx & !3) * 4 + (ly & 3) * 4);
        let on_screen = mx * tx <= self.screen_x_max && my * ty <= self.screen_y_max;
        entry | on_screen as u32
    }
}

/// A render target: `SGXAddRenderTarget` for one surface.
pub struct RenderTarget {
    /// Pixels across.
    pub width: u32,
    /// Lines.
    pub height: u32,
    /// The macro tiles.
    pub tiling: Tiling,
    /// `SGXMKIF_HWRTDATASET`, with its RT data.
    pub rt_data_set: Buffer,
    /// The count of renders kicked (`sPendingCountDevAddr`).
    pub pending: Buffer,
    /// `SGXMKIF_HWRENDERDETAILS`, [`RENDER_DETAILS`] of them used in turn, so that a kick does
    /// not rewrite the 3D registers of a render still in flight.
    pub details: [Buffer; RENDER_DETAILS],
    /// Region headers, per RT data and core.
    pub regions: [[Buffer; 3]; RT_DATA],
    /// Tail pointers, per core.
    pub tails: [Buffer; 3],
    /// The background object's vertices (the special object).
    pub special: Buffer,
    /// `ui32BGObjPtr1`: the special object for `ISPBgObjTag`.
    pub bg_obj_ptr: u32,
    /// The RT data the next render uses.
    selected: Cell<usize>,
    frame: Cell<u32>,
}

impl RenderTarget {
    /// The device address of RT data `n`.
    pub fn rt_data(&self, n: usize) -> u32 {
        self.rt_data_set.va + 0x18 + n as u32 * HWRTDATA_SIZE
    }

    /// RT data `n`'s `ui32CommonStatus`.
    pub fn common_status(&self, n: usize) -> u32 {
        self.rt_data_set.read(0x18 + n as u32 * HWRTDATA_SIZE + 0x70)
    }

    /// The RT data set's `ui32CompleteCount`: renders the microkernel finished.
    pub fn complete_count(&self) -> u32 {
        self.rt_data_set.read(0x04)
    }

    /// Renders kicked and not finished: the pending count less the complete count. [`kick`]
    /// takes at most [`RT_DATA`] (one an RT data).
    pub fn in_flight(&self) -> u32 {
        self.pending.read(0).wrapping_sub(self.complete_count())
    }

    /// The render details of the last render kicked.
    pub fn last_details(&self) -> &Buffer {
        &self.details[(self.frame.get() as usize + RENDER_DETAILS - 1) % RENDER_DETAILS]
    }
}

/// `SGXAddRenderTarget` and `SetupRTDataSet` for a `width` × `height` surface rendered with
/// `context`: no MSAA, no rotation, one render per frame.
pub fn create_target(memory: &mut Memory, context: &RenderContext, width: u32, height: u32) -> Result<RenderTarget, Error> {
    if width == 0 || height == 0 || width > 2048 || height > 2048 {
        return Err(Error::Size);
    }
    let tiling = Tiling::new(width, height);
    let (m, tx, ty) = (tiling.macro_tiles, tiling.mtile_x, tiling.mtile_y);

    // The render details, each with the lock that goes with it.
    let first = memory.alloc(KERNEL_DATA_HEAP, 0x49C, 0x20, sgx_mem::CONSISTENT)?;
    let mut details = [first; RENDER_DETAILS];
    for (i, slot) in details.iter_mut().enumerate() {
        if i > 0 {
            *slot = memory.alloc(KERNEL_DATA_HEAP, 0x49C, 0x20, sgx_mem::CONSISTENT)?;
        }
        let lock = memory.alloc(SYNC_HEAP, 8, 4, sgx_mem::CONSISTENT)?;
        slot.write(0x104, lock.va); // sAccessDevAddr
    }

    let pending = memory.alloc(KERNEL_DATA_HEAP, 4, 0x20, sgx_mem::KERNEL)?;
    let set = memory.alloc(KERNEL_DATA_HEAP, RT_DATA as u32 * HWRTDATA_SIZE + 0x18, 0x20, sgx_mem::KERNEL)?;

    let power = tiling.width().max(m * ty).next_power_of_two();
    let tail_size = power * power * 8;
    let mut tails = [first; 3];
    for tail in &mut tails {
        *tail = memory.alloc(TA_DATA_HEAP, tail_size, 0x40, sgx_mem::PLAIN)?;
    }
    let mut controls = [first; 3];
    for control in &mut controls {
        *control = memory.alloc(TA_DATA_HEAP, 0x80, 0x10, sgx_mem::PLAIN)?;
    }
    let mut otpms = [first; 3];
    for otpm in &mut otpms {
        *otpm = memory.alloc(TA_DATA_HEAP, 0x90, 0x100, sgx_mem::PLAIN)?;
    }

    // The special object: the background object's three vertices (x, y in 1/16 pixel from
    // −1024, z = 1.0) after their texture coordinates.
    let special = memory.alloc(PARAMETERS_HEAP, 0x200, 0x1000, sgx_mem::PROTECTED)?;
    let base = 0x3FF8;
    let x_right = (width + 0x400) * 16 - 8;
    let y_bottom = (height + 0x400) * 16 - 8;
    special.write_words(
        0,
        &[
            0, 0, 0, // the PDS state, from the kick's aui32SpecObject
            0, 0, ONE, 0, 0, ONE, // texture coordinates (rotation 0, BGObjUCoord 1.0)
            2, 0,
            base << 16 | base, ONE,
            base | x_right << 16, ONE,
            base << 16 | y_bottom, ONE,
        ],
    );
    let pim = memory.alloc(PARAMETERS_HEAP, 0x100, 0x10, sgx_mem::PLAIN)?;
    let bg_obj_ptr = ((special.va - PARAMETERS_HEAP) & 0x0FFF_FFFF) >> 4 | 0x0200_0000;

    set.write(0x00, pending.va); // sPendingCountDevAddr
    set.write(0x04, 0); // ui32CompleteCount
    set.write(0x08, tiling.width()); // ui32MTileWidth
    set.write(0x14, RT_DATA as u32); // ui32NumRTData

    let region_size = (m * ty * tiling.width() * 12 + 0x10B) & !0xFF;
    let mut regions = [[first; 3]; RT_DATA];
    for (n, cores) in regions.iter_mut().enumerate() {
        for region in cores.iter_mut() {
            *region = memory.alloc(TA_DATA_HEAP, region_size, 0x40, sgx_mem::PLAIN)?;
        }
        let state = memory.alloc(TA_DATA_HEAP, 0x6E8, 0x10, sgx_mem::PLAIN)?;
        let lut = memory.alloc(KERNEL_DATA_HEAP, m * m * 12, 0x20, sgx_mem::KERNEL)?;
        let mut last_index = 0;
        let mut last_entry = 0;
        for mx in 0..m {
            for my in 0..m {
                let index = mx * m + my;
                let entry = tiling.last_region(mx, my);
                lut.write(4 * index, entry);
                if entry & 1 != 0 {
                    last_index = index;
                    last_entry = entry;
                }
            }
        }

        let rt = 0x18 + n as u32 * HWRTDATA_SIZE;
        set.write(rt, context.hw.va); // sHWRenderContextDevAddr
        set.write(rt + 0x04, 0); // sHWRenderDetailsDevAddr
        set.write(rt + 0x08, last_index); // ui32LastMTIdx
        set.write(rt + 0x0C, m * m); // ui16NumMTs
        set.write(rt + 0x10, (tx * ty) >> 4); // ui32NumTileBlocksPerMT
        set.write(rt + 0x14, tx * ty * 12 + 12); // ui32MTRegionArraySize
        set.write(rt + 0x18, lut.va); // sLastRgnLUTDevAddr
        for core in 0..3 {
            let c = 4 * core as u32;
            set.write(rt + 0x1C + c, cores[core].va); // sRegionArrayDevAddr
            set.write(rt + 0x28 + c, cores[core].va + (last_entry & !1)); // sLastRegionDevAddr
            set.write(rt + 0x44 + c, controls[core].va); // sContextControlDevAddr
            set.write(rt + 0x50 + c, otpms[core].va); // sContextOTPMDevAddr
            set.write(rt + 0x5C + c, tails[core].va); // asTailPtrDevAddr
        }
        set.write(rt + 0x34, special.va); // sBGObjBaseDevAddr
        set.write(rt + 0x38, state.va); // sContextStateDevAddr
        set.write(rt + 0x3C, pim.va); // sPIMTableDevAddr
        set.write(rt + 0x40, 0); // ui32VDMPIM
        set.write(rt + 0x68, tail_size); // ui32TailSize
        set.write(rt + 0x6C, set.va + rt + 0x70); // sRTStatusDevAddr: its ui32CommonStatus
        set.write(rt + 0x70, 0x10); // ui32CommonStatus
    }

    Ok(RenderTarget {
        width,
        height,
        tiling,
        rt_data_set: set,
        pending,
        details,
        regions,
        tails,
        special,
        bg_obj_ptr,
        selected: Cell::new(0),
        frame: Cell::new(0),
    })
}

// ---------------------------------------------------------------------------------------
// The programs of a frame with only the background object in it
// ---------------------------------------------------------------------------------------

/// A 32-bit surface in GPU memory, `0x00RRGGBB` per pixel (`PVRSRV_PIXEL_FORMAT_XRGB8888`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Surface {
    /// Device virtual address of the first pixel.
    pub va: u32,
    /// Pixels across.
    pub width: u32,
    /// Lines.
    pub height: u32,
    /// Bytes from one line to the next.
    pub stride: u32,
}

/// The pixel event program's template: `g_pui32PDSPixelEvent` from `libsrv_um.so`
/// (`tools/sgx_blobs.py`), 100 bytes.
pub const PIXEL_EVENT_SIZE: usize = 0x64;

/// A vertex of a [`Triangle`]: its position, and a colour packed as GLES packs its clear
/// colour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vertex {
    /// Without a viewport, pixels from the left edge; with one, normalised device
    /// coordinates (-1 left, 1 right).
    pub x: f32,
    /// Without a viewport, pixels from the top edge; with one, -1 bottom, 1 top (as GL).
    pub y: f32,
    /// Depth; with a viewport, -1 near, 1 far.
    pub z: f32,
    /// The colour, four 8-bit channels, byte 0 red (measured), byte 3 alpha; the vertex
    /// program unpacks byte *i* into output 4 + *i*.
    pub colour: u32,
    /// The texture coordinates, 0.0 to 1.0 across the texture (a mesh with a texture only;
    /// iterated as their own varying, texture coordinate 0).
    pub u: f32,
    /// See [`Vertex::u`]; 0.0 the top line.
    pub v: f32,
}

/// The bytes of a [`Vertex`] in GPU memory: x, y, z, colour, u, v; the vertex PDS program DMAs
/// them into primary attributes pa0..pa5.
const VERTEX_SIZE: u32 = 24;

/// How the colour is iterated across a triangle: the pixel program's FPU iterator word
/// (`SetupIteratorsAndTextureLookups` for the colour varying, `SetupFragmentShaderForClear`):
/// 0xf components, the colour V0 (0xa000), 0x01c00000 for V0 with an 8-bit result, 0x02000000
/// on the last iterator of a program (measured: without it the 3D pass hangs), and GLES's
/// 0x0c000000 for a varying.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shading {
    /// One colour, the first vertex's: the clear's iterator, 0x03c0a00f.
    Flat,
    /// Interpolated between the vertices: GLES's iterator for the colour varying, 0x0fc0a00f.
    Gouraud,
}

impl Shading {
    /// The FPU iterator word, as the only (so the last) iterator.
    pub fn iterator(self) -> u32 {
        match self {
            Shading::Flat => 0x03C0_A00F,
            Shading::Gouraud => 0x0FC0_A00F,
        }
    }
}

/// The viewport transform, in the surface's pixels with y down (`ApplyViewport`,
/// `ApplyDepthRange`): normalised device coordinates (x, y, z) go to (`x` + (1 + x) *
/// `width` / 2, `y` + (1 - y) * `height` / 2), depth `near` + (1 + z) * (`far` - `near`) / 2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Viewport {
    /// The left edge, in pixels.
    pub x: f32,
    /// The top edge, in pixels.
    pub y: f32,
    /// Pixels across.
    pub width: f32,
    /// Pixels down.
    pub height: f32,
    /// `glDepthRangef`'s near value.
    pub near: f32,
    /// Its far value.
    pub far: f32,
}

impl Viewport {
    /// The six words of the MTE state: x centre and scale, y centre and scale, z centre and
    /// scale (the y scale negative: GL's y points up).
    fn words(&self) -> [u32; 6] {
        [
            self.x + self.width * 0.5,
            self.width * 0.5,
            self.y + self.height * 0.5,
            -self.height * 0.5,
            (self.far + self.near) * 0.5,
            (self.far - self.near) * 0.5,
        ]
        .map(f32::to_bits)
    }

    /// Where normalised device coordinates (`x`, `y`) land, in pixels.
    pub fn to_pixels(&self, x: f32, y: f32) -> (f32, f32) {
        (self.x + (1.0 + x) * self.width * 0.5, self.y + (1.0 - y) * self.height * 0.5)
    }

    /// The normalised device coordinates of pixel position (`x`, `y`).
    pub fn from_pixels(&self, x: f32, y: f32) -> (f32, f32) {
        ((x - self.x) * 2.0 / self.width - 1.0, 1.0 - (y - self.y) * 2.0 / self.height)
    }
}

/// The ISP's depth compare (`glDepthFunc`: the GL enum − 0x200, at bit 22 of ISP A). A pixel
/// passes when its depth compares so with the depth already there; the background object
/// leaves `ISPBgObjDepth` (1.0) in every pixel first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Compare {
    /// Never passes.
    Never = 0,
    /// Nearer than what is there.
    Less = 1,
    /// Equal.
    Equal = 2,
    /// Nearer or equal.
    LessEqual = 3,
    /// Farther.
    Greater = 4,
    /// Not equal.
    NotEqual = 5,
    /// Farther or equal.
    GreaterEqual = 6,
    /// Always passes: no depth test.
    Always = 7,
}

/// How a triangle uses the depth the ISP keeps for each pixel of a tile (on chip: one render
/// needs no depth buffer in memory).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Depth {
    /// The test.
    pub compare: Compare,
    /// Whether a pixel that passes writes its depth (`glDepthMask`; bit 20 of ISP A clear).
    pub write: bool,
}

impl Depth {
    /// No depth test and no depth write: what GLES sets with `GL_DEPTH_TEST` off, the clear's.
    pub const OFF: Depth = Depth { compare: Compare::Always, write: false };
    /// GL's usual `glDepthFunc(GL_LESS)` with depth writes on.
    pub const LESS: Depth = Depth { compare: Compare::Less, write: true };

    /// The depth bits of ISP A.
    fn isp_a(self) -> u32 {
        (self.compare as u32) << 22 | if self.write { 0 } else { 0x10_0000 }
    }
}

/// A blend factor (`glBlendFunc`'s), numbered as `BlendFuncSeparate` numbers them. The
/// constant colour's (`GL_CONSTANT_COLOR` and the like, 11 to 14) are not here: `libGLESv2`
/// blends with them by a longer program (`SOPWM`s, the constant in the secondaries).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Factor {
    /// 0.
    Zero = 0,
    /// 1.
    One = 1,
    /// The source's colour (its alpha, for alpha).
    SrcColour = 2,
    /// 1 − the source's colour.
    OneMinusSrcColour = 3,
    /// The source's alpha.
    SrcAlpha = 4,
    /// 1 − the source's alpha.
    OneMinusSrcAlpha = 5,
    /// The framebuffer is XRGB8888 (no alpha bits), so 1, as `ReplaceDestinationAlpha` makes it.
    DstAlpha = 6,
    /// 0, as [`Factor::DstAlpha`] is 1.
    OneMinusDstAlpha = 7,
    /// The destination's colour.
    DstColour = 8,
    /// 1 − the destination's colour.
    OneMinusDstColour = 9,
    /// min(source alpha, 1 − destination alpha) for the colour, 1 for alpha; a source factor
    /// only.
    SrcAlphaSaturate = 10,
}

/// A blend equation (`glBlendEquation`'s), numbered as `glBlendEquationSeparate` numbers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Equation {
    /// source × its factor + destination × its factor
    Add = 1,
    /// source × its factor − destination × its factor
    Subtract = 2,
    /// destination × its factor − source × its factor
    ReverseSubtract = 3,
    /// The smaller of source and destination (the factors not used).
    Min = 4,
    /// The larger.
    Max = 5,
}

/// Blending as `glBlendFuncSeparate` and `glBlendEquationSeparate` set it, with `GL_BLEND` on:
/// the colour channels by one equation and pair of factors, alpha by another. The SGX has no
/// blending of its own: `libGLESv2` (`CreateFBBlendUSECode`, `SetupUSEFragmentShader`) puts the
/// pixel program's result in a primary attribute rather than o0 and adds one `sop2` that
/// blends it with o0, the colour already in the tile, into o0; and ISP A marks the
/// triangles translucent ([`Blend::translucent`]), so the ISP neither hides what is under them
/// nor what they cover, and runs the pixel programs in the order drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blend {
    /// The colour channels' equation.
    pub colour: Equation,
    /// Alpha's.
    pub alpha: Equation,
    /// The colour channels' factor for the source (the pixel program's result).
    pub src_colour: Factor,
    /// Theirs for the destination (what the tile has).
    pub dst_colour: Factor,
    /// Alpha's for the source.
    pub src_alpha: Factor,
    /// Alpha's for the destination.
    pub dst_alpha: Factor,
}

/// `libGLESv2`'s tables for `sop2` (`aui32SOP2*`), by factor (by equation, for the operations).
/// A factor selects at w1[8:6] (the source's colour), w1[5:3] (the destination's colour),
/// w1[21:20] and w1[10:9] (their alpha): zero, the source's colour, the destination's, the
/// source's alpha, the destination's, the saturated alpha; one minus it with w1[24], w1[15],
/// w1[11] and w1[2]. Index 15 is the saturated alpha seen from the other side (flipped).
const SOP2_FLIP: [u8; 16] = [0, 1, 8, 9, 6, 7, 4, 5, 2, 3, 15, 11, 12, 13, 14, 10];
const SOP2_ALPHA_OP: [u32; 6] = [0, 0, 0x1_0000, 0x1_0000, 0x2_0000, 0x3_0000];
const SOP2_COLOUR_OP: [u32; 6] = [0, 0, 0x4_0000, 0x4_0000, 0x8_0000, 0xC_0000];
const SOP2_COLOUR_SRC1: [u32; 16] = [
    0,
    0x0100_0000,
    0x40,
    0x0100_0040,
    0xC0,
    0x0100_00C0,
    0x100,
    0x0100_0100,
    0x80,
    0x0100_0080,
    0x140,
    0,
    0,
    0,
    0,
    0x0100_0140,
];
const SOP2_COLOUR_SRC2: [u32; 16] =
    [0, 0x8000, 0x8, 0x8008, 0x18, 0x8018, 0x20, 0x8020, 0x10, 0x8010, 0x28, 0, 0, 0, 0, 0x8028];
const SOP2_ALPHA_SRC1: [u32; 16] = [
    0, 0x800, 0x10_0000, 0x10_0800, 0x10_0000, 0x10_0800, 0x20_0000, 0x20_0800, 0x20_0000, 0x20_0800, 0x800, 0, 0, 0,
    0, 0x800,
];
const SOP2_ALPHA_SRC2: [u32; 16] =
    [0, 0x4, 0x200, 0x204, 0x200, 0x204, 0x400, 0x404, 0x400, 0x404, 0x4, 0, 0, 0, 0, 0x4];

impl Blend {
    /// `glBlendFunc(src, dst)`: both the colour's and alpha's factors, added.
    pub const fn func(src: Factor, dst: Factor) -> Blend {
        Blend {
            colour: Equation::Add,
            alpha: Equation::Add,
            src_colour: src,
            dst_colour: dst,
            src_alpha: src,
            dst_alpha: dst,
        }
    }

    /// GL's usual "over": the source by its alpha over what is there.
    pub const OVER: Blend = Blend::func(Factor::SrcAlpha, Factor::OneMinusSrcAlpha);

    /// `self` with `glBlendEquation(equation)`: for the colour and alpha both.
    pub const fn equation(self, equation: Equation) -> Blend {
        Blend { colour: equation, alpha: equation, ..self }
    }

    /// The factors as `CreateFBBlendUSECode` takes them: 1 and 1 under min and max, the
    /// destination's alpha replaced (the framebuffer has none).
    fn factors(&self) -> [usize; 4] {
        let replace = |f: Factor| match f {
            Factor::DstAlpha => 1,
            Factor::OneMinusDstAlpha => 0,
            f => f as usize,
        };
        let colour_min_max = matches!(self.colour, Equation::Min | Equation::Max);
        let alpha_min_max = matches!(self.alpha, Equation::Min | Equation::Max);
        let pick = |f: Factor, min_max: bool| if min_max { 1 } else { replace(f) };
        [
            pick(self.src_colour, colour_min_max),
            pick(self.dst_colour, colour_min_max),
            pick(self.src_alpha, alpha_min_max),
            pick(self.dst_alpha, alpha_min_max),
        ]
    }

    /// Whether the triangles are translucent to the ISP (`GetFBBlendType`): some destination
    /// factor not zero, or a source factor reading the destination.
    pub fn translucent(&self) -> bool {
        let [cs, cd, a_s, ad] = self.factors();
        let reads_destination = |f: usize| (6..=10).contains(&f);
        cd != 0 || ad != 0 || reads_destination(cs) || reads_destination(a_s)
    }

    /// Whether blending leaves the colour as it is (`GetFBBlendType`'s "none": source × 0 and
    /// destination × 1, not subtracted), so nothing needs drawing: ISP A then writes no colour.
    /// (`GetFBBlendType` lets min and max through too, where the factors do not count; not here.)
    fn keeps_destination(&self) -> bool {
        let keeps = |e: Equation| matches!(e, Equation::Add | Equation::ReverseSubtract);
        keeps(self.colour)
            && keeps(self.alpha)
            && (self.src_colour, self.dst_colour, self.src_alpha, self.dst_alpha)
                == (Factor::Zero, Factor::One, Factor::Zero, Factor::One)
    }

    /// The pass type and colour write bits of ISP A (`ValidateState`): 0x200000 (no colour)
    /// where blending keeps the destination, else pass type 1 (translucent) at bits 25–27
    /// where [`Blend::translucent`]; `depth`, ISP A's depth bits, settles a pass type with
    /// neither depth nor colour written back to 0, as `ValidateState` does.
    fn isp_a(blend: Option<&Blend>, depth: u32) -> u32 {
        let bits = match blend {
            Some(b) if b.keeps_destination() => 0x20_0000,
            Some(b) if b.translucent() => 0x200_0000,
            _ => 0,
        };
        if (depth | bits) & 0x30_0000 == 0x30_0000 { bits & !0x0E00_0000 } else { bits }
    }

    /// The `sop2` that blends the pixel program's result in pa`source` with o0 into o0, as
    /// `CreateFBBlendUSECode` makes it (no colour mask): w0 the operations (the colour's at
    /// w0[19:18], alpha's at w0[17:16], w0[14] alpha's sources the other way round from the
    /// colour's), the sources (slot 1 the source in the primaries, slot 2 o0; swapped for a
    /// reverse subtract, the factors flipped to match); w1 the opcode (0x80000000), skip
    /// invalid (0x800000), the factors, the destination o0 (bank 1). Without the end flag.
    fn sop2(&self, source: u32) -> [u32; 2] {
        let [mut cs, mut cd, mut a_s, mut ad] = self.factors();
        let (colour, alpha) = (self.colour as u32, self.alpha as u32);
        let (slots, reversed) = if self.colour == Equation::ReverseSubtract {
            (cs, cd, a_s, ad) =
                (SOP2_FLIP[cd] as usize, SOP2_FLIP[cs] as usize, SOP2_FLIP[ad] as usize, SOP2_FLIP[a_s] as usize);
            // Slot 1 o0 (bank 1), slot 2 the primary attribute (bank 2 at w0[29:28]).
            (0x4000_0000 | 0x2000_0000 | source, alpha == 2)
        } else {
            // Slot 1 the primary attribute (bank 2 at w0[31:30]), slot 2 o0 (bank 1).
            (0x8000_0000 | source << 7 | 0x1000_0000, alpha == 3)
        };
        let w0 = SOP2_ALPHA_OP[alpha as usize] | SOP2_COLOUR_OP[colour as usize] | slots | (reversed as u32) << 14;
        let w1 = 0x8080_0001 | SOP2_COLOUR_SRC1[cs] | SOP2_COLOUR_SRC2[cd] | SOP2_ALPHA_SRC1[a_s] | SOP2_ALPHA_SRC2[ad];
        [w0, w1]
    }
}

/// One triangle, drawn as `libGLESv2` draws: an MTE state block (ISP and TSP control words,
/// the pixel program, the viewport), the vertex program that writes position and colour,
/// and a VDM primitive block of three indices. Without a viewport it is the clear's
/// primitive (`SendClearPrims`): positions in pixels, MTE control 0x10000.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Triangle {
    /// The corners.
    pub vertices: [Vertex; 3],
    /// Flat or interpolated colour.
    pub shading: Shading,
    /// The viewport transform, if the positions are normalised device coordinates.
    pub viewport: Option<Viewport>,
    /// The depth test.
    pub depth: Depth,
    /// A transform of the positions, done by a vertex program of this code's own (see
    /// [`transform_vertex_code`]); without one, the clear's, which passes them through.
    pub transform: Option<Affine>,
    /// A transform of the colour, done by a pixel program of this code's own (see
    /// [`colour_pixel_code`]); without one, the clear's, which writes it as it is iterated.
    pub colour: Option<ColourAffine>,
    /// A surface sampled by the pixel program ([`TEXTURE_PIXEL_CORE`]) at the vertices'
    /// texture coordinates ([`Vertex::u`], [`Vertex::v`]), interpolated between them as texture
    /// coordinate 0. It takes the place of the colour (and of `colour` and `shading`), unless
    /// `modulate`.
    pub texture: Option<Surface>,
    /// With a texture, the texel multiplied by the vertex colour (GL's `GL_MODULATE`; as GLES2
    /// links two varyings: the colour, interpolated, as texture coordinate 0 in four floats,
    /// the texture coordinates as texture coordinate 1; [`MODULATE_PIXEL_CORE`]).
    pub modulate: bool,
    /// A pixel program of this code's own, in the place of the colour (and of `colour`; no
    /// texture with it): see [`OwnPixel`].
    pub own: Option<OwnPixel>,
}

/// [`Triangle::own`]: a pixel program of this code's own, which tests an instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OwnPixel {
    /// Tests red − blue (of the colour, iterated as floats) with the condition into a
    /// predicate and writes white where it holds, black elsewhere ([`predicate_pixel_code`]).
    Predicate(Predicate),
    /// The bitwise instructions on the packed colour ([`BITWISE_PIXEL_CORE`]).
    Bitwise,
    /// The integer instructions on the packed colour ([`INTEGER_PIXEL_CORE`]).
    Integer,
    /// Probe `k` of [`Programs::add_probes`]: a program of constants whose result is pa0,
    /// the pixel's packed colour, read back to see what an instruction does.
    Probe(u8),
}

/// [`OwnPixel::Predicate`]: the condition, and how the program obeys the predicate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Predicate {
    /// The test of red − blue.
    pub cond: usse::Cond,
    /// A branch over the black where the predicate holds ([`PREDICATE_BRANCH_CORE`]), instead
    /// of a predicated `limm` ([`PREDICATE_PIXEL_CORE`]).
    pub branch: bool,
}

/// A transform of each pixel's colour, in 0.0..1.0 per channel (red, green, blue, alpha):
/// `scale` × colour + `bias`, clamped to 0.0..1.0 by the pack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColourAffine {
    /// Per channel factor.
    pub scale: [f32; 4],
    /// Per channel offset.
    pub bias: [f32; 4],
}

/// The FPU iterator's single precision result (four floats a colour, not packed bytes).
const FLOAT_ITERATION: u32 = 0x10_0000;

/// The temporaries [`colour_pixel_code`] uses: r0..r3.
const COLOUR_TEMPS: u32 = 4;

/// The secondary attributes [`colour_pixel_code`] reads: the scale in sa0..sa3, the bias in
/// sa4..sa7 ([`ColourAffine::uniforms`]).
const COLOUR_SECONDARIES: u32 = 8;

/// The core of [`colour_pixel_code`]: red and green, blue and alpha, scaled and biased by the
/// uniforms in the secondary attributes, then packed to bytes over the colour.
pub const COLOUR_PIXEL_CORE: &str = "
    vmad.skipinv r0.xy, pa0, sa0, sa4
    vmad.skipinv r2.xy, pa2, sa2, sa6
    vpcku8f32.skipinv.scale pa0, r0, r2, xyzw
";

impl ColourAffine {
    /// The secondary attributes [`colour_pixel_code`] reads: scale, then bias.
    pub fn uniforms(&self) -> [u32; COLOUR_SECONDARIES as usize] {
        let mut words = [0; COLOUR_SECONDARIES as usize];
        for (w, v) in words.iter_mut().zip(self.scale.iter().chain(self.bias.iter())) {
            *w = v.to_bits();
        }
        words
    }
}

/// The pixel program of a [`Triangle`] with a colour transform, assembled by [`usse`]: the same
/// code for any transform, whose values the secondary program loads
/// ([`ColourAffine::uniforms`], [`uniform_program`]). The FPU iterator leaves the colour as
/// four floats in pa0..pa3:
///
///     phas
///     COLOUR_PIXEL_CORE                          the transform and the pack
///     mov o0, pa0                                the clear's, which ends the program
pub fn colour_pixel_code() -> [u32; 10] {
    let mut code = [0; 10];
    code[..2].copy_from_slice(&PHAS);
    assemble_into(COLOUR_PIXEL_CORE, &mut code[2..8]);
    code[8..].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
    code
}

/// The most words [`uniform_program`] loads: one DMA burst (`EncodeDmaBurst`).
pub const MAX_UNIFORMS: usize = 256;

/// The PDS program that loads uniforms into the secondary attributes, as `libGLESv2`'s
/// `WritePDSUSEShaderSAProgram` has `PDSGeneratePixelShaderSAProgram` make it (for vertex and
/// pixel programs alike; run under an emulator): one DMA burst of the words at `values`
/// (`count` of them, at most [`MAX_UNIFORMS`]) to sa0 up, then the dummy USSE program `dummy`
/// (its task control word) started. The same words as the MTE state copy; what a burst lands
/// in, primary or secondary attributes, is the kind of program it runs as. 32 bytes of data.
fn uniform_program(values: u32, count: u32, dummy: u32) -> [u32; 11] {
    [values, count - 1, 0, 0, dummy, 0, 0, 0, 0x0701_8113, 0x0704_01A5, 0xAF00_0000]
}

/// The uniforms `words` in GPU memory and the PDS program in `heap` that loads them
/// ([`uniform_program`]), with its data size in bytes.
fn uniforms(memory: &mut impl Allocator, heap: u32, words: &[u32], dummy: u32) -> Result<(Buffer, u32), Error> {
    let values = memory.alloc_words(GENERAL_HEAP, words, 16, sgx_mem::PLAIN)?;
    let program = uniform_program(values.va, words.len() as u32, dummy);
    Ok((memory.alloc_words(heap, &program, 16, sgx_mem::PLAIN)?, 32))
}

/// The temporaries [`TEXTURE_PIXEL_CORE`] uses: none, the texel goes back over the
/// coordinates.
const TEXTURE_TEMPS: u32 = 0;

/// The FPU iterator of texture coordinate 0 (`SetupIteratorsAndTextureLookups` for a
/// `USP_HW_PSINPUT_COORD_TC0` iteration): its iterator position (0) at bit 12, 0xf, 0x01000000,
/// two dimensions ((2 − 1) << 22), F32 (no format bit: a coordinate is a float unless asked
/// for F16 0x20000000 or C10 0x10000000), GLES's 0x0c000000 always, and the last iterator's
/// 0x02000000.
const TEXCOORD0_ITERATOR: u32 = 0x0F40_000F;

/// The FPU iterators of a texture modulated by the colour, as `SetupIteratorsAndTextureLookups`
/// makes them for two varyings: texture coordinate 0 the colour, four dimensions ((4 − 1) <<
/// 22), into pa0..pa3; texture coordinate 1 (position 1 at bit 12) the texture coordinates,
/// two dimensions, the last, into pa4, pa5.
const MODULATE_ITERATORS: [u32; 2] = [0x0DC0_000F, 0x0F40_100F];

/// The temporaries [`MODULATE_PIXEL_CORE`] uses: r0 the texel, r2..r5 its channels as floats.
const MODULATE_TEMPS: u32 = 6;

/// The pixel program of a texture modulated by the colour, after `phas`: the texel sampled at
/// texture coordinate 1 (pa4, pa5) as the surface packs it, its four bytes unpacked to floats
/// in 0.0..1.0 (`vpckf32u8`, two an instruction), multiplied by the colour's four floats
/// (pa0..pa3) two channels an instruction, and packed back to bytes over pa0. The TAG state in
/// sa0..sa3 as for [`TEXTURE_PIXEL_CORE`]. (A sample's `.f32` result is not this: from a
/// byte texture it gives no floats a channel; measured.)
pub const MODULATE_PIXEL_CORE: &str = "
    smp2d.skipinv r0, pa4, sa0, drc0
    wdf drc0
    vpckf32u8.skipinv.scale r2, r0, xyzw
    vpckf32u8.skipinv.scale r4, r0, zwzw
    vmul.skipinv r2.xy, r2, pa0
    vmul.skipinv r4.xy, r4, pa2
    vpcku8f32.skipinv.scale pa0, r2, r4, xyzw
";

/// `phas`, [`MODULATE_PIXEL_CORE`], then the clear's `mov o0, pa0`, which ends the program.
fn modulate_pixel_code() -> [u32; 18] {
    let mut code = [0; 18];
    code[..2].copy_from_slice(&PHAS);
    assemble_into(MODULATE_PIXEL_CORE, &mut code[2..16]);
    code[16..].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
    code
}

/// The pixel program of a [`Triangle`] with a predicate: the condition on red − blue (the
/// colour iterated as four floats in pa0..pa3; channel 0 of `vadd` with −b, which subtracts:
/// pa0 − pa2) into p0, the difference not written; then white where p0 holds, black elsewhere,
/// by a predicated `limm` or by a branch. Returns the code and its length in words.
///
///     phas
///     vadd.skipinv.t<cond> _, p0, pa0, -pa2
///     PREDICATE_PIXEL_CORE  or  PREDICATE_BRANCH_CORE
///     mov o0, pa0                                the clear's, which ends the program
pub fn predicate_pixel_code(p: Predicate) -> ([u32; 12], usize) {
    let mut code = [0; 12];
    code[..2].copy_from_slice(&PHAS);
    let test = usse::Inst::new_test(
        usse::Op::Vadd,
        usse::Test { cond: p.cond, chan: usse::Chan::C0 },
        &[usse::Operand::discard(), usse::Operand::p(0), usse::Operand::pa(0), usse::Operand::pa(2).neg()],
    )
    .with(usse::Mods::SKIPINV);
    code[2..4].copy_from_slice(&usse::encode(&test).expect("the test encodes"));
    let n = if p.branch {
        assemble_into(PREDICATE_BRANCH_CORE, &mut code[4..10]);
        10
    } else {
        assemble_into(PREDICATE_PIXEL_CORE, &mut code[4..8]);
        8
    };
    code[n..n + 2].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
    (code, n + 2)
}

/// The pixel program of [`OwnPixel::Bitwise`]: `phas`, [`BITWISE_PIXEL_CORE`], the clear's
/// `mov o0, pa0`.
pub fn bitwise_pixel_code() -> [u32; 22] {
    let mut code = [0; 22];
    code[..2].copy_from_slice(&PHAS);
    assemble_into(BITWISE_PIXEL_CORE, &mut code[2..20]);
    code[20..].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
    code
}

/// The temporaries [`BITWISE_PIXEL_CORE`] uses: r0..r2.
const BITWISE_TEMPS: u32 = 3;
/// Its primaries as the pixel's registers count them: the colour in pa0, and pa1 unused.
/// With 1, r2 was pa0 (measured: after `limm r2`, pa0 read what it wrote), as if the
/// temporaries began at an even register after the primaries (r0 at 2) in the pixel's
/// registers, 4 of them ([`pixel_dms`]: primaries + temporaries, rounded up to 4).
const BITWISE_PRIMARIES: u32 = 2;

/// The seven bitwise instructions on the packed colour pa0. As the iterator gives it, red is
/// byte 0 (0xaabbggrr, the vertex colour's order); the framebuffer's red is byte 2, the PBE
/// swaps them (measured: `shl pa0, pa0, #8` moved red to green, `or pa0, pa0, #0xff` made
/// red 0xff). Out: red stays, green 0xff − blue, blue 0xff where blue was 0x80 or more (its
/// top bit, spread by `asr`), 0 elsewhere. A shift by a register, by immediates, and two
/// complemented immediates (`~#0xffff`: 0xffff0000).
pub const BITWISE_PIXEL_CORE: &str = "
    limm.skipinv r2, #16
    shl.skipinv r0, pa0, #8          ; bb gg rr 00
    asr.skipinv r0, r0, r2           ; ss ss bb gg
    rol.skipinv r1, pa0, #24         ; rr aa bb gg
    and.skipinv r1, r1, ~#0xffff     ; rr aa 00 00
    shr.skipinv r1, r1, #24          ; 00 00 00 rr
    and.skipinv r0, r0, ~#0xff       ; ss ss bb 00
    or.skipinv r0, r0, r1            ; ss ss bb rr
    xor.skipinv pa0, r0, #0xff00     ; ss ss ~bb rr
";

/// The pixel program of [`OwnPixel::Integer`]: `phas`, [`INTEGER_PIXEL_CORE`], the clear's
/// `mov o0, pa0`.
pub fn integer_pixel_code() -> [u32; 20] {
    let mut code = [0; 20];
    code[..2].copy_from_slice(&PHAS);
    assemble_into(INTEGER_PIXEL_CORE, &mut code[2..18]);
    code[18..].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
    code
}

/// The temporaries [`INTEGER_PIXEL_CORE`] uses: r0..r3 (with two primaries, as
/// [`BITWISE_PRIMARIES`]).
const INTEGER_TEMPS: u32 = 4;

/// The integer instructions on the packed colour pa0 (0xaabbggrr): red and blue inverted in
/// the two 16-bit lanes of `isubu16` (0xff − each), green 3 × (green >> 2) by `imul16`, put
/// back by a 32-bit `imae` add.
pub const INTEGER_PIXEL_CORE: &str = "
    limm.skipinv r3, #0x00ff00ff
    and.skipinv r0, pa0, r3              ; lanes: rr, bb
    isubu16.skipinv r0, r3, r0           ; lanes: 0xff - rr, 0xff - bb
    shr.skipinv r1, pa0, #10
    and.skipinv r1, r1, #0x3f            ; gg >> 2
    imul16.skipinv r1, r1, #3            ; 3 (gg >> 2), up to 189
    shl.skipinv r1, r1, #8
    imae.skipinv.u32 pa0, r1.lo, #1, r0  ; 32 bits: green over the lanes
";

/// After [`predicate_pixel_code`]'s test: the packed colour black, then white where p0 holds.
pub const PREDICATE_PIXEL_CORE: &str = "
    limm.skipinv pa0, #0
    p0 limm.skipinv pa0, #0xffffffff
";

/// The same by a branch: white, and where p0 holds a branch over the black (to the clear's
/// `mov`, which follows).
pub const PREDICATE_BRANCH_CORE: &str = "
    limm.skipinv pa0, #0xffffffff
    p0 br done
    limm.skipinv pa0, #0
done:
";

/// The pixel program of a [`Triangle`] with a texture after `phas`, assembled by [`usse`]:
/// the FPU iterator ([`TEXCOORD0_ITERATOR`]) leaves texture coordinate 0 as two floats in
/// pa0, pa1; the secondary program ([`texture_secondary_program`]) has put the TAG state in
/// sa0..sa3. The texel comes back through data-return counter 0 as the surface packs it
/// (the TAG words as the background object's, which a sample from USSE takes as they are).
pub const TEXTURE_PIXEL_CORE: &str = "
    smp2d.skipinv pa0, pa0, sa0, drc0
    wdf drc0
";

/// `phas`, [`TEXTURE_PIXEL_CORE`], then the clear's `mov o0, pa0`, which ends the program
/// (`libGLESv2`'s words; `libusc`'s `mov.skipinv.end` differs from them in bit 21 of the
/// second word and has not been run).
fn texture_pixel_code() -> [u32; 8] {
    let mut code = [0; 8];
    code[..2].copy_from_slice(&PHAS);
    assemble_into(TEXTURE_PIXEL_CORE, &mut code[2..6]);
    code[6..].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
    code
}

/// The secondary pixel PDS program that writes the four `words` into secondary attributes
/// sa0..sa3 and starts the USSE program at `code` (`PDSGenerateStaticPixelShaderSAProgram`
/// with four DAW words at offset 0 and a USE kick, run under an emulator: the data is the
/// task control, then each word and its register << 8). Returns the program and its data
/// size in bytes.
fn texture_secondary_program(code: u32, words: &[u32; 4]) -> ([u32; 18], u32) {
    #[rustfmt::skip]
    let program = [
        code, 0, 0, 0,
        words[0], 0x000, words[1], 0x100, words[2], 0x200, words[3], 0x300,
        0x0700_01A5, 0x0705_81A6, 0x0760_1B06, 0x0709_81A6, 0x0760_2B06, 0xAF00_0000,
    ];
    (program, 48)
}

/// Assembles `src`, which must fill `out` exactly (the programs here are constant text, the
/// same as `exynos_5410_usse`'s tests check against `libusc`'s words).
fn assemble_into(src: &str, out: &mut [u32]) {
    match usse::assemble(src, out) {
        Ok(n) if n == out.len() => {}
        Ok(n) => panic!("program of {n} words, {} expected", out.len()),
        Err(e) => panic!("{e}"),
    }
}

/// A 2D affine transform of a vertex position, before the viewport: x' = `xx`·x + `xy`·y +
/// `x`, y' = `yx`·x + `yy`·y + `y`; z passes through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    /// x' per x.
    pub xx: f32,
    /// x' per y.
    pub xy: f32,
    /// y' per x.
    pub yx: f32,
    /// y' per y.
    pub yy: f32,
    /// x' offset.
    pub x: f32,
    /// y' offset.
    pub y: f32,
}

impl Affine {
    /// A rotation by `angle` radians (counterclockwise with y up) and a scale by `scale`
    /// about (`cx`, `cy`), given its sine and cosine (no `libm` here).
    pub const fn rotate_scale(sin: f32, cos: f32, scale: f32, cx: f32, cy: f32) -> Affine {
        let (xx, xy, yx, yy) = (scale * cos, -scale * sin, scale * sin, scale * cos);
        Affine { xx, xy, yx, yy, x: cx - xx * cx - xy * cy, y: cy - yx * cx - yy * cy }
    }

    /// Where it takes (`x`, `y`).
    pub const fn apply(&self, x: f32, y: f32) -> (f32, f32) {
        (self.xx * x + self.xy * y + self.x, self.yx * x + self.yy * y + self.y)
    }
}

/// The temporaries [`transform_vertex_code`] uses: r0, r1.
const TRANSFORM_TEMPS: u32 = 2;

/// The core of [`transform_vertex_code`]: column 0 · x + offset, column 1 · y + that, z passed
/// through; the columns and the offset are uniforms in the secondary attributes, pairs for the
/// x and y lanes ([`Affine::uniforms`]). (`vmad`'s first source takes only temporaries and
/// primary attributes, so the position is that one, its lane chosen by the swizzle.)
pub const TRANSFORM_VERTEX_CORE: &str = "
    vmad.skipinv r0.xy, pa0.xxxx, sa0, sa4
    vmad.skipinv o0.xy, pa0.yyyy, sa2, r0
    mov.skipinv o2, pa2
";

impl Affine {
    /// The secondary attributes [`transform_vertex_code`] reads: column 0 (`xx`, `yx`) in
    /// sa0, sa1, column 1 (`xy`, `yy`) in sa2, sa3, the offset in sa4, sa5.
    pub fn uniforms(&self) -> [u32; 6] {
        [self.xx, self.yx, self.xy, self.yy, self.x, self.y].map(f32::to_bits)
    }
}

/// The vertex program of a [`Triangle`] with a transform: the clear's
/// ([`CLEAR_VERTEX_CODE`]), with the copy of the position replaced by the transform,
/// assembled by [`usse`]: two `vmad`s on the x and y lanes, the same code for any transform,
/// whose values the vertex secondary update loads ([`Affine::uniforms`], [`uniform_program`]).
///
///     phas
///     TRANSFORM_VERTEX_CORE
///     the rest of the clear's
pub fn transform_vertex_code() -> [u32; 20] {
    let mut code = [0; 20];
    code[..2].copy_from_slice(&CLEAR_VERTEX_CODE[..2]);
    assemble_into(TRANSFORM_VERTEX_CORE, &mut code[2..8]);
    // The rest of the clear's: o3 = 1.0, the colour unpacked to o4..o7, the emit.
    code[8..].copy_from_slice(&CLEAR_VERTEX_CODE[4..]);
    code
}

/// The texture coordinates' copy in a vertex program of a mesh with a texture: u and v (pa4,
/// pa5) to texture coordinate 0, outputs o4 and o5, right after the position.
pub const TEXCOORD_VERTEX_CORE: &str = "
    mov.skipinv o4, pa4
    mov.skipinv o5, pa5
";

/// The same with the texture modulated by the colour: u and v to texture coordinate 1,
/// outputs o8 and o9, after the colour's four (texture coordinate 0).
pub const TEXCOORD1_VERTEX_CORE: &str = "
    mov.skipinv o8, pa4
    mov.skipinv o9, pa5
";

/// The vertex program of a mesh of kind `kind` ([`VertexKind`]), and how many words of it there
/// are: the clear's ([`CLEAR_VERTEX_CODE`]) with the copy of the position replaced by the
/// transform ([`transform_vertex_code`]) if the mesh has one, and with a texture the texture
/// coordinates ([`TEXCOORD_VERTEX_CORE`]) in place of the colour.
///
///     phas
///     mov o0..2, pa0..2  or  TRANSFORM_VERTEX_CORE
///     mov o3, 1.0
///     the colour unpacked to o4..o7  or  TEXCOORD_VERTEX_CORE  or  both, TEXCOORD1_VERTEX_CORE
///     emitvertex, end
fn vertex_program(kind: VertexKind) -> ([u32; 24], usize) {
    let mut code = [0; 24];
    let mut n = 0;
    let mut put = |words: &[u32]| {
        code[n..n + words.len()].copy_from_slice(words);
        n += words.len();
    };
    put(&CLEAR_VERTEX_CODE[..2]);
    if kind.transform {
        put(&transform_vertex_code()[2..8]);
    } else {
        put(&CLEAR_VERTEX_CODE[2..4]);
    }
    put(&CLEAR_VERTEX_CODE[4..6]);
    let mut texcoords = [0; 4];
    match (kind.texture, kind.modulate) {
        (true, false) => {
            assemble_into(TEXCOORD_VERTEX_CORE, &mut texcoords);
            put(&texcoords);
        }
        (true, true) => {
            put(&CLEAR_VERTEX_CODE[6..14]);
            assemble_into(TEXCOORD1_VERTEX_CORE, &mut texcoords);
            put(&texcoords);
        }
        (false, _) => put(&CLEAR_VERTEX_CODE[6..14]),
    }
    put(&CLEAR_VERTEX_CODE[14..]);
    (code, n)
}

/// The primary attributes a vertex program has: a [`Vertex`], pa0..pa5.
const VERTEX_PRIMARIES: u32 = VERTEX_SIZE / 4;

/// The last word of a primitive block for a vertex program with `primaries` primary
/// attributes, `temps` temporaries and `outputs` output words (`CalculateVertexDMSInfo`,
/// checked under an emulator for 6 to 32 primaries, 0 to 8 temporaries, 0 to 64 secondaries,
/// which change nothing), without the PDS data size: the output size, 2 × its 128-bit words
/// + 1 at bit 24 (0x05 up to 8 words, 0x07 up to 12, 0x09 for 16), 0x800000, the USSE
/// registers a vertex takes (primaries and temporaries) in 128-bit units at bit 9.
fn dms_word5(primaries: u32, temps: u32, outputs: u32) -> u32 {
    let mut registers = primaries + temps;
    if (registers + 3) & 0xC == 0 {
        registers += 4;
    }
    (outputs.div_ceil(4) * 2 + 1) << 24 | 0x80_0000 | ((registers * 4 + 15) >> 4) << 9
}

/// The most meshes (each a state update and a primitive block) a [`Scene`] draws.
pub const MAX_MESHES: usize = 64;

/// The state emit USSE program for `count` words (`USEGenWriteStateEmitProgram`, as
/// `InitSpecialUSECodeBlocks` writes 1 to 16 of them): `phas`, one `mov` of the words from
/// the primary attributes to the outputs (repeat count − 1 in bits 12..15 of the second
/// word), the emit. Words from `libGLESv2` run under an emulator (`docs/gpu-render.md`).
fn state_emit_code(count: u32) -> [u32; 6] {
    [PHAS[0], PHAS[1], 0xA000_0000, 0x50A1_0009 | (count - 1) << 12, 0xA020_0000, 0xFB2F_4000]
}

/// The clear primitive's vertex program (`USEGenWriteSpecialObjVtxProgram`,
/// `USEGEN_CLEAR_PACKEDCOL`): the position (attributes 0..2) to outputs 0..2, 1.0 to output 3,
/// the packed colour (attribute 3) unpacked to four floats in outputs 4..7, the end of the
/// vertex.
const CLEAR_VERTEX_CODE: [u32; 16] = [
    0x0000_0000, 0xFA44_0700, // phas
    0xA000_0000, 0x50A1_2009, // mov o0..2, pa0..2
    0x4204_00C0, 0x3882_0501, // mov o3, 1.0
    0xA084_0180, 0x40A0_0185, // unpckf32 o4, pa3.b0
    0xA08D_4181, 0x40A0_0189, // unpckf32 o5, pa3.b1
    0xA0D6_8182, 0x40A0_0185, // unpckf32 o6, pa3.b2
    0xA0DF_C183, 0x40A0_0189, // unpckf32 o7, pa3.b3
    0xA020_0000, 0xFB27_5000, // emit the vertex, end
];

/// The clear's pixel program for colour mask 0xf (`USEGenWriteClearPixelProgram`): the
/// iterated colour, already packed by the FPU iterator, to the output.
const CLEAR_PIXEL_CODE: [u32; 4] = [PHAS[0], PHAS[1], 0xA000_0000, 0x50A5_0009];

/// The output selects and texture coordinate selects of `mesh`'s vertex program.
///
/// The output selects (`LinkVertexFragmentPrograms`): the words a vertex, 0x1000 the position;
/// the clear's 8 words, the position and the colour (V0, 0x800), or as GLES2 links a
/// texture coordinate varying, 6 words, the position and texture coordinate 0, its
/// dimensions in the texture coordinate selects (1 << 3n for two), its precision bit (1 << n)
/// clear for high (F32). Modulated: 10 words, the colour as texture coordinate 0 in four
/// dimensions (7) and the coordinates as texture coordinate 1 (1 << 3).
fn selects(mesh: &Mesh) -> (u32, u32) {
    if let Some(own) = &mesh.pixel {
        return own.shader.selects();
    }
    match (mesh.texture.is_some(), mesh.modulate) {
        (true, false) => (0x0600_1000, 1),
        (true, true) => (0x0A00_1000, 0xF),
        (false, _) => (0x0800_1800, 0),
    }
}

/// The MTE state block (`GLES2EmitState`; the clear's in `SendClearPrims`): a header of
/// which words follow, then ISP A (bit 0 of the header), ISP B (1), the PDS words (6), the
/// viewport (8), the output selects (10), the MTE control (12), the texture coordinate
/// selects and precision (14, 15). Colour written, no stencil, no region clip.
/// Returns the words and how many there are.
fn mte_state(mesh: &Mesh, pds: &[u32; 3]) -> ([u32; 16], u32) {
    let mut words = [0; 16];
    let mut header = 0xD443;
    let mut body = [0; 15];
    let mut n = 0;
    // ISP A: the depth test, the pass type (0 opaque, 1 translucent where the pixel program
    // blends), primitive type 0 (triangles), ISP B follows.
    let depth = mesh.depth.isp_a();
    body[n] = depth | Blend::isp_a(mesh.pixel.as_ref().and_then(|p| p.shader.blend()), depth) | 0x200;
    body[n + 1] = 0xF << 12; // ISP B: colour mask
    n += 2;
    body[n..n + 3].copy_from_slice(pds);
    n += 3;
    if let Some(viewport) = &mesh.viewport {
        header |= 0x100;
        body[n..n + 6].copy_from_slice(&viewport.words());
        n += 6;
    }
    let (outputs, texcoords) = selects(mesh);
    body[n] = outputs;
    // MTE control: the clear's 0x10000 (positions in pixels), or a draw's 0x88000, with the
    // cull mode in its low bits (ValidateState; 0x88001 and 0x88002 cull one winding or the
    // other).
    body[n + 1] = if mesh.viewport.is_some() { 0x8_8000 | mesh.cull as u32 } else { 0x1_0000 };
    body[n + 2] = texcoords; // texture coordinate selects
    body[n + 3] = 0; // their precision
    n += 4;
    words[0] = header;
    words[1..=n].copy_from_slice(&body[..n]);
    (words, n as u32 + 1)
}

/// Indices of [`Triangle::mesh`].
static TRIANGLE_INDICES: [u16; 3] = [0, 1, 2];

impl Triangle {
    /// The triangle as a [`Mesh`] of one: indices 0, 1, 2.
    pub fn mesh(&self) -> Mesh<'_> {
        Mesh {
            vertices: &self.vertices,
            indices: &TRIANGLE_INDICES,
            shading: self.shading,
            viewport: self.viewport,
            depth: self.depth,
            transform: self.transform,
            colour: self.colour,
            texture: self.texture,
            modulate: self.modulate,
            own: self.own,
            vertex: None,
            cull: Cull::None,
            layout: None,
            pixel: None,
            buffers: None,
        }
    }
}

/// The most indices one primitive block takes (`DrawElementsIndexBO` splits a draw into
/// batches of at most 0x3fffff; the count field of the block's first word is 22 bits).
pub const MAX_INDICES: usize = 0x3F_FFFF;

/// Triangles that share one state, drawn as `glDrawElements(GL_TRIANGLES, ...)` draws them
/// (`DrawElementsIndexBO`, `GLES2EmitState`): one MTE state update, then one VDM primitive
/// block over all the indices (16-bit, a triangle list), each three a triangle in order. The
/// vertex program runs once for each vertex an index names, so shared corners are shared.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mesh<'a> {
    /// The vertices, as [`Triangle`]'s.
    pub vertices: &'a [Vertex],
    /// Three a triangle, each below `vertices.len()`; at most [`MAX_INDICES`].
    pub indices: &'a [u16],
    /// As [`Triangle::shading`].
    pub shading: Shading,
    /// As [`Triangle::viewport`].
    pub viewport: Option<Viewport>,
    /// As [`Triangle::depth`].
    pub depth: Depth,
    /// As [`Triangle::transform`].
    pub transform: Option<Affine>,
    /// As [`Triangle::colour`].
    pub colour: Option<ColourAffine>,
    /// As [`Triangle::texture`].
    pub texture: Option<Surface>,
    /// As [`Triangle::modulate`].
    pub modulate: bool,
    /// As [`Triangle::own`].
    pub own: Option<OwnPixel>,
    /// A vertex program of our own in the place of the one the mesh's kind has (and of
    /// `transform`), with its uniforms: see [`OwnVertex`].
    pub vertex: Option<OwnVertex<'a>>,
    /// Which triangles are dropped by their winding on screen.
    pub cull: Cull,
    /// Vertices of a layout of our own in the place of `vertices` (which is then not read),
    /// for a vertex program of our own (`vertex`) that reads them where the layout puts them.
    pub layout: Option<Layout<'a>>,
    /// A pixel program of our own, with its uniforms and textures, in the place of every
    /// other pixel side (`shading`, `colour`, `texture`, `modulate`, `own`); with a vertex
    /// program of our own (`vertex`) that writes its varyings ([`PixelShader`]).
    pub pixel: Option<OwnPixelProgram<'a>>,
    /// Vertices and indices already in GPU memory, in the place of `layout`'s words and
    /// `indices` (which are then not read): nothing of them is copied into the scene. With a
    /// `layout` of the same stride, for its elements.
    pub buffers: Option<Buffers<'a>>,
}

/// Vertices in GPU memory, put there once and drawn by any number of scenes ([`Buffers`]):
/// words, a vertex every `stride` (one stream, interleaved, as [`Layout::words`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VertexBuffer {
    /// The words.
    pub buffer: Buffer,
    /// Words from one vertex to the next.
    pub stride: u32,
    /// Vertices.
    pub count: u32,
}

impl VertexBuffer {
    /// `words`, a vertex every `stride`, in `alloc` (pages that must outlive every scene drawing
    /// them).
    pub fn new(alloc: &mut impl Allocator, words: &[u32], stride: u32) -> Result<VertexBuffer, Error> {
        if stride == 0 || words.is_empty() || !words.len().is_multiple_of(stride as usize) {
            return Err(Error::Vertex);
        }
        let buffer = alloc.alloc_words(GENERAL_HEAP, words, 16, sgx_mem::PLAIN)?;
        Ok(VertexBuffer { buffer, stride, count: (words.len() / stride as usize) as u32 })
    }
}

/// Indices in GPU memory (16-bit, two a word, as a scene's own), put there once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexBuffer {
    /// The indices.
    pub buffer: Buffer,
    /// How many: three a triangle.
    pub count: u32,
    /// The largest, which the vertices drawn with it must have.
    pub max: u16,
}

impl IndexBuffer {
    /// `indices` (whole triangles, at most [`MAX_INDICES`]) in `alloc` (pages that must
    /// outlive every scene drawing them).
    pub fn new(alloc: &mut impl Allocator, indices: &[u16]) -> Result<IndexBuffer, Error> {
        if indices.is_empty() || !indices.len().is_multiple_of(3) || indices.len() > MAX_INDICES {
            return Err(Error::Indices);
        }
        let buffer = index_words(alloc, indices)?;
        let max = indices.iter().copied().max().unwrap_or(0);
        Ok(IndexBuffer { buffer, count: indices.len() as u32, max })
    }
}

/// [`Mesh::buffers`]: a mesh's vertices and indices in GPU memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffers<'a> {
    /// The vertices, laid out by the mesh's [`Layout`] (its stride theirs).
    pub vertices: &'a VertexBuffer,
    /// The indices, each below the vertices' count.
    pub indices: &'a IndexBuffer,
}

/// `indices` in GPU memory from `alloc`, 16 bits, two a word.
fn index_words(alloc: &mut impl Allocator, indices: &[u16]) -> Result<Buffer, Error> {
    let buffer = alloc.alloc(GENERAL_HEAP, (2 * indices.len() as u32).next_multiple_of(4), 16, sgx_mem::PLAIN)?;
    for (i, pair) in indices.chunks(2).enumerate() {
        let high = pair.get(1).copied().unwrap_or(0);
        buffer.write(4 * i as u32, pair[0] as u32 | (high as u32) << 16);
    }
    Ok(buffer)
}

/// The most varyings a [`PixelShader`] has (GLES2's ten texture coordinates).
pub const MAX_VARYINGS: usize = 10;
/// The most instructions the core of a [`PixelShader`] has.
pub const PIXEL_INSTRUCTIONS: usize = 64;

/// A pixel program of our own, in GPU memory, and the varyings it takes, each of 2 to 4
/// floats, linked as GLES2 links its varyings (texture coordinates 0 up, F32,
/// `LinkVertexFragmentPrograms`): the vertex program writes them after the position (o4 up,
/// one after another: o4 + the dimensions before), and the FPU iterators interpolate them
/// (perspective correct) into the pixel's primary attributes ([`PixelShader::input`]: one
/// after another too, but a varying of 3 floats takes 4 registers, the fourth 1.0).
///
/// The code: `phas`, a core (from `exynos_5410_usc`, say) that reads the varyings, the
/// textures' states and the uniforms in the secondary attributes ([`OwnPixelProgram`]) and
/// leaves the colour packed (four bytes, red first) in pa0, then the clear's `mov o0, pa0`,
/// or a [`Blend`]'s `sop2` ([`PixelShader::blended`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PixelShader {
    program: PixelProgram,
    varyings: [u8; MAX_VARYINGS],
    count: usize,
    blend: Option<Blend>,
}

impl PixelShader {
    /// Puts `core` (USSE words, `temps` temporaries) in `memory` (pages that must outlive every
    /// scene drawing it), with the PDS program that iterates `varyings` (their dimensions)
    /// for it.
    pub fn new(memory: &mut Memory, core: &[u32], temps: u32, varyings: &[u8]) -> Result<PixelShader, Error> {
        PixelShader::blended(memory, core, temps, varyings, None)
    }

    /// As [`PixelShader::new`], the result blended into the tile by `blend` (see [`Blend`]): the
    /// last instruction its `sop2` (pa0 with o0 into o0, the end flag at w1[18] as
    /// `SetupUSEFragmentShader` sets it) in the place of `mov o0, pa0`.
    pub fn blended(
        memory: &mut Memory,
        core: &[u32],
        temps: u32,
        varyings: &[u8],
        blend: Option<Blend>,
    ) -> Result<PixelShader, Error> {
        if core.len() > 2 * PIXEL_INSTRUCTIONS
            || core.len() % 2 != 0
            || varyings.is_empty()
            || varyings.len() > MAX_VARYINGS
            || varyings.iter().any(|d| !(2..=4).contains(d))
            || blend
                .is_some_and(|b| b.dst_colour == Factor::SrcAlphaSaturate || b.dst_alpha == Factor::SrcAlphaSaturate)
        {
            return Err(Error::Pixel);
        }
        let mut code = [0; 2 * PIXEL_INSTRUCTIONS + 4];
        let n = core.len();
        code[..2].copy_from_slice(&PHAS);
        code[2..2 + n].copy_from_slice(core);
        let last = match &blend {
            Some(b) => {
                let [w0, w1] = b.sop2(0);
                [w0, w1 | 0x4_0000]
            }
            None => [CLEAR_PIXEL_CODE[2], CLEAR_PIXEL_CODE[3]],
        };
        code[2 + n..4 + n].copy_from_slice(&last);
        let a = &mut Packed::new(memory);
        let pixel_use = a.alloc_words(PIXEL_USSE_HEAP, &code[..4 + n], 16, sgx_mem::PLAIN)?;
        let (words, len, data) = iteration_pds(pixel_code(&pixel_use) | (temps + 3) >> 2 << 24, varyings);
        let pds = a.alloc_words(PDS_PIXEL_HEAP, &words[..len], 16, sgx_mem::PLAIN)?;
        let primaries = varyings.iter().map(|&d| registers(d)).sum();
        let mut v = [0; MAX_VARYINGS];
        v[..varyings.len()].copy_from_slice(varyings);
        Ok(PixelShader {
            program: PixelProgram { pds, data, primaries, temps },
            varyings: v,
            count: varyings.len(),
            blend,
        })
    }

    /// How it blends, if it does.
    pub fn blend(&self) -> Option<&Blend> {
        self.blend.as_ref()
    }

    /// The varyings' dimensions.
    pub fn varyings(&self) -> &[u8] {
        &self.varyings[..self.count]
    }

    /// The primary attribute varying `k` starts at: the registers of those before it
    /// ([`registers`]: a varying of 3 floats takes 4).
    pub fn input(&self, k: usize) -> u32 {
        self.varyings[..k].iter().map(|&d| registers(d)).sum()
    }

    /// The output selects and the texture coordinate selects (`LinkVertexFragmentPrograms`):
    /// the vertex's words (4 + the varyings' dimensions) << 24 | 0x1000 (the position), and
    /// for varying *n* at bit 3*n* 1, 3 or 7 for 2, 3 or 4 dimensions.
    fn selects(&self) -> (u32, u32) {
        let mut texcoords = 0;
        for (n, &d) in self.varyings().iter().enumerate() {
            texcoords |= [0, 0, 1, 3, 7][d as usize] << (3 * n);
        }
        let words: u32 = self.varyings().iter().map(|&d| d as u32).sum();
        ((4 + words) << 24 | 0x1000, texcoords)
    }
}

/// [`Mesh::pixel`]: a [`PixelShader`], and what it reads in the secondary attributes: each
/// texture's TAG state (sa0..sa3 the first's, sa4..sa7 the second's, and so on; XRGB8888
/// surfaces as [`Triangle::texture`]'s), then the uniforms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OwnPixelProgram<'a> {
    /// The code.
    pub shader: PixelShader,
    /// The textures it samples (`smp2d` with the state at sa4*j*).
    pub textures: &'a [Texture],
    /// Its uniforms, from sa4 × the textures up.
    pub uniforms: &'a [u32],
}

/// The pixel's primary attributes a varying of `dimensions` floats is iterated into: 2, 4 or 4.
/// Measured: iterated with a layer size of 2 (3 registers), a varying of 3 floats gave only
/// its first 2; with 3, all three and 1.0 after them (as w), the next varying after that.
pub const fn registers(dimensions: u8) -> u32 {
    if dimensions == 3 { 4 } else { dimensions as u32 }
}

/// The words of [`iteration_pds`]'s program at most.
const ITERATION_PDS_WORDS: usize = 16 + MAX_VARYINGS + 2;

/// The PDS program that iterates varyings of `dimensions` (F32, texture coordinates 0 up) into
/// the primary attributes and starts the pixel program `task`, as `PDSGeneratePixelShaderProgram`
/// makes it with no texture loads (under an emulator, for 1 to 10 iterators): the data, the task
/// control, 6, 0, then an FPU iterator a word (`SetupIteratorsAndTextureLookups`: its position
/// << 12, (dimensions − 1) << 22, 0x0d00000f, the last's 0x02000000), padded to 16 bytes; the
/// code, a DOUTI a varying (its layer size, its [`registers`] − 1, at bit 4; its data word's
/// address), the start, the end. Returns the words, how many, and the data size in bytes.
fn iteration_pds(task: u32, dimensions: &[u8]) -> ([u32; ITERATION_PDS_WORDS], usize, u32) {
    let mut words = [0; ITERATION_PDS_WORDS];
    let n = dimensions.len();
    words[..3].copy_from_slice(&[task, 6, 0]);
    for (k, &d) in dimensions.iter().enumerate() {
        let last = if k == n - 1 { 0x0200_0000 } else { 0 };
        words[3 + k] = (k as u32) << 12 | (d as u32 - 1) << 22 | 0x0D00_000F | last;
    }
    let data = (3 + n).div_ceil(4) * 4;
    words[data] = 0x0700_01B5;
    for (k, &d) in dimensions.iter().enumerate() {
        let k = k as u32;
        let address = 4 * (3 + k) + k % 4;
        let layer = registers(d) - 1;
        words[data + 1 + k as usize] = 0x0700_0002 | layer << 4 | address << 8 | (k + 5) / 4 * 4 << 16;
    }
    words[data + 1 + n] = 0xAF00_0000;
    (words, data + 2 + n, 4 * data as u32)
}

/// Vertices as words, a vertex every `stride` words (one stream, interleaved), each DMAed
/// into the primary attributes by `elements`: what the vertex program reads, and where.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layout<'a> {
    /// The vertices.
    pub words: &'a [u32],
    /// Words from one vertex to the next.
    pub stride: u32,
    /// What of a vertex goes where; 1 to [`MAX_ELEMENTS`].
    pub elements: &'a [Element],
}

/// [`Layout::elements`]: `size` words from `offset` into a vertex, DMAed to pa`register` up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Element {
    /// Words into the vertex.
    pub offset: u32,
    /// Words, 1 to [`MAX_ELEMENT_WORDS`].
    pub size: u32,
    /// The first primary attribute.
    pub register: u32,
}

/// The most elements a [`Layout`] has (`PDS_VERTEX_STREAM`'s 16).
pub const MAX_ELEMENTS: usize = 16;
/// The most words an [`Element`] has: 32 (128 bytes, as `PDSGenerateVertexShaderProgram`
/// encodes it under an emulator; its DMA's size field may take more, not checked).
pub const MAX_ELEMENT_WORDS: u32 = 32;
/// The most primary attributes a [`Layout`] fills.
pub const MAX_PRIMARIES: u32 = 32;

impl Layout<'_> {
    /// Its vertices.
    pub fn count(&self) -> usize {
        if self.stride == 0 { 0 } else { self.words.len() / self.stride as usize }
    }

    /// The primary attributes its elements fill (pa0 up to this one, not including it), if
    /// the layout is one this code takes: 1 to [`MAX_ELEMENTS`] elements, each of 1 to
    /// [`MAX_ELEMENT_WORDS`] inside the stride, none past [`MAX_PRIMARIES`].
    pub fn check(&self) -> Option<u32> {
        if self.elements.is_empty() || self.elements.len() > MAX_ELEMENTS {
            return None;
        }
        let mut primaries = 0;
        for e in self.elements {
            if e.size == 0
                || e.size > MAX_ELEMENT_WORDS
                || e.offset + e.size > self.stride
                || e.register + e.size > MAX_PRIMARIES
            {
                return None;
            }
            primaries = primaries.max(e.register + e.size);
        }
        Some(primaries)
    }
}

/// The words of [`vertex_pds`]'s program at most.
const VERTEX_PDS_WORDS: usize = 4 * MAX_ELEMENTS + 4 + MAX_ELEMENTS + 3;

/// The PDS program that DMAs each vertex of a stream at `address`, `stride` bytes apart, by
/// `elements`, then starts the vertex program `task` (`PDSGenerateVertexShaderProgram` under an
/// emulator, one stream, 1 to 3 elements): the data, 16 bytes an element (its address,
/// (its size in words - 1) | its register << 8, the stride on the first only), then the task
/// control; the code: the stream's set-up, a DMA per element (its data's word offset at bit
/// 16), the start (the task control's word offset at bit 16), the end. Returns the words, how
/// many, and the data size in bytes.
fn vertex_pds(address: u32, stride: u32, elements: &[Element], task: u32) -> ([u32; VERTEX_PDS_WORDS], usize, u32) {
    let mut words = [0; VERTEX_PDS_WORDS];
    let n = elements.len();
    for (k, e) in elements.iter().enumerate() {
        let first_stride = if k == 0 { stride } else { 0 };
        words[4 * k..4 * k + 4].copy_from_slice(&[address + 4 * e.offset, (e.size - 1) | e.register << 8, first_stride, 0]);
    }
    words[4 * n..4 * n + 4].copy_from_slice(&[task, 0, 0, 0]);
    let mut at = 4 * n + 4;
    words[at] = 0x6780_0072;
    at += 1;
    for k in 0..n as u32 {
        words[at] = 0x2F01_91A3 + (4 * k << 16);
        at += 1;
    }
    words[at] = 0x0300_01F5 | (4 * n as u32) << 16;
    words[at + 1] = 0xAF00_0000;
    (words, at + 2, 16 * (n as u32 + 1))
}

/// Which triangles the MTE drops by their winding as seen on the screen (`glCullFace`,
/// `glFrontFace`): the MTE control's low bits, as `ValidateState` sets them (0x88001, 0x88002).
/// Only with a viewport (the clear's primitive is never culled). Measured (`gpu_render_test`'s
/// cube): GL's usual back face culling, counterclockwise front faces with y up, is
/// [`Cull::Clockwise`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cull {
    /// None.
    None = 0,
    /// Those whose corners go clockwise on the screen.
    Clockwise = 1,
    /// Those whose corners go counterclockwise on the screen.
    Counterclockwise = 2,
}

/// [`Mesh::vertex`]: a vertex program of our own ([`VertexProgram`]) and the uniforms it
/// reads, loaded into sa0 up by the vertex secondary update before the mesh's primitive block.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OwnVertex<'a> {
    /// The code.
    pub program: VertexProgram,
    /// Its secondary attributes, sa0 up; at most [`MAX_UNIFORMS`].
    pub uniforms: &'a [u32],
}

/// The most instructions the core of a [`VertexProgram`] has.
pub const VERTEX_INSTRUCTIONS: usize = 64;

/// A vertex program of our own, in GPU memory: `phas`, a core (from `exynos_5410_usc`, say),
/// the emit of the vertex and the end. The core reads the [`Vertex`] in pa0..pa5 (x, y, z,
/// the packed colour, u, v) and its uniforms in the secondary attributes, and writes the
/// vertex the mesh's pixel side takes: the position in o0..o3 (x, y, z, w in clip space, the
/// MTE divides by w), then by the mesh's kind ([`selects`]) the colour as four floats in
/// o4..o7, or the texture coordinates in o4, o5 (or, modulated, after the colour in o8, o9).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VertexProgram {
    code: Buffer,
    temps: u32,
}

impl VertexProgram {
    /// Puts `core` (USSE words, `temps` temporaries) in `memory` (pages that must outlive every
    /// scene drawing it).
    pub fn new(memory: &mut Memory, core: &[u32], temps: u32) -> Result<VertexProgram, Error> {
        if core.len() > 2 * VERTEX_INSTRUCTIONS || core.len() % 2 != 0 {
            return Err(Error::Vertex);
        }
        let mut code = [0; 2 * VERTEX_INSTRUCTIONS + 4];
        let n = core.len();
        code[..2].copy_from_slice(&PHAS);
        code[2..2 + n].copy_from_slice(core);
        code[2 + n..4 + n].copy_from_slice(&CLEAR_VERTEX_CODE[14..]);
        let code = Packed::new(memory).alloc_words(VERTEX_USSE_HEAP, &code[..4 + n], 16, sgx_mem::PLAIN)?;
        Ok(VertexProgram { code, temps })
    }
}

/// Bytes the VDM reads past the end of its control stream (the terminate), kept mapped after
/// every stream (what they hold does not matter: it stops at the terminate). Measured: a stream with 84 bytes after it before an unmapped page took a BIF
/// fault at that page (requestor 8, the VDM), and every kick after it was Busy; with 980, and
/// with these 512 at the end of a page, none (docs/gpu-render.md). `libGLESv2` writes its streams
/// into a circular buffer, whose rest is mapped.
const VDM_READ_AHEAD: u32 = 512;

/// What a frame's kick needs: its VDM control stream, and the [`Output`]'s values the kick
/// names.
pub struct Scene {
    /// The VDM control stream (`ui32VDMCtrlStreamBase`).
    pub vdm: Buffer,
    /// The pixel event PDS program (`ui32EDMPixelPDSAddr`), the output's.
    pub pixel_event: Buffer,
    /// The background object's PDS state (`aui32SpecObject`), the output's.
    pub spec_object: [u32; 3],
    /// How many meshes it draws.
    pub meshes: usize,
    /// The tiles no primitive reaches are left as the target has them (`ISPIPFMisc` without
    /// 0x100): not even the background object is drawn there. Primitives are binned by blocks
    /// of 2 x 2 tiles (32 pixels, measured), so a primitive inside a block renders that
    /// block's four tiles. False ([`Scene::new`]): every tile is rendered.
    pub skip_empty: bool,
}

/// How a mesh's vertex program differs from the others: with a transform of its own, with
/// texture coordinates (in place of the colour, or after it when modulated).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct VertexKind {
    transform: bool,
    texture: bool,
    modulate: bool,
}

impl VertexKind {
    /// The kinds there are, in the order of [`Programs`]' vertex programs.
    const ALL: [VertexKind; 6] = [
        VertexKind { transform: false, texture: false, modulate: false },
        VertexKind { transform: false, texture: true, modulate: false },
        VertexKind { transform: false, texture: true, modulate: true },
        VertexKind { transform: true, texture: false, modulate: false },
        VertexKind { transform: true, texture: true, modulate: false },
        VertexKind { transform: true, texture: true, modulate: true },
    ];

    fn of(mesh: &Mesh) -> usize {
        let texture = match (mesh.texture.is_some(), mesh.modulate) {
            (false, _) => 0,
            (true, false) => 1,
            (true, true) => 2,
        };
        3 * mesh.transform.is_some() as usize + texture
    }
}

/// A pixel program as [`Programs`] keeps it: its PDS program (the task control word and the FPU
/// iterators, in front of the USSE code), the PDS data size, and what its DMS info needs.
#[derive(Clone, Copy, Debug, PartialEq)]
struct PixelProgram {
    pds: Buffer,
    data: u32,
    primaries: u32,
    temps: u32,
}

/// The pixel programs [`Programs`] keeps: six, then a flat and a Gouraud one for each
/// predicate condition, with a predicated `limm` and with a branch; then the bitwise
/// instructions' flat and Gouraud, the integer instructions'.
const PIXEL_KINDS: usize = 10 + 4 * usse::Cond::ALL.len();

/// Which of [`Programs`]' pixel programs draws `mesh`: the clear's flat or Gouraud, the colour
/// transform's flat or Gouraud, the texture's, the modulated texture's, then a predicate's flat
/// or Gouraud for each condition, then the bitwise instructions' flat or Gouraud.
fn pixel_kind(mesh: &Mesh) -> usize {
    let gouraud = (mesh.shading == Shading::Gouraud) as usize;
    match mesh.own {
        Some(OwnPixel::Predicate(p)) => {
            let k = usse::Cond::ALL.iter().position(|&c| c == p.cond).unwrap_or(0);
            return 6 + 4 * k + 2 * p.branch as usize + gouraud;
        }
        Some(OwnPixel::Bitwise) => return 6 + 4 * usse::Cond::ALL.len() + gouraud,
        Some(OwnPixel::Integer) => return 8 + 4 * usse::Cond::ALL.len() + gouraud,
        // Not one of `pixel`'s: `Programs::probes`.
        Some(OwnPixel::Probe(_)) => return 0,
        None => {}
    }
    match (&mesh.texture, &mesh.colour) {
        (Some(_), _) if mesh.modulate => 5,
        (Some(_), _) => 4,
        (None, Some(_)) => 2 + gouraud,
        (None, None) => gouraud,
    }
}

/// The program cache: every program a scene uses that is the same for any scene, put in GPU
/// memory once (packed, a few pages in all), so that a frame uploads only what is its own:
/// vertices, indices, uniforms, MTE states, the PDS programs that name them, the VDM stream.
///
/// The dummy pixel and vertex programs (what a secondary program starts), the dummy secondary
/// pixel program, the terminate's USSE program and secondary update, the PT-off and background
/// object USSE programs, a pixel program for each kind of mesh ([`pixel_kind`]: its
/// USSE code and its PDS program, whose FPU iterators depend only on the kind), a vertex
/// program for each of the six [`VertexKind`]s, and the state emit program for each count of
/// words.
pub struct Programs {
    dummy_pixel: u32,
    dummy_vertex: u32,
    secondary: Buffer,
    terminate_use: Buffer,
    sa_update: Buffer,
    pt_off: Buffer,
    bg_use: Buffer,
    pixel: [PixelProgram; PIXEL_KINDS],
    vertex: [Buffer; 6],
    emit: [Buffer; 16],
    /// [`OwnPixel::Probe`]'s programs, the first `probe_count` of them.
    probes: [PixelProgram; MAX_PROBES],
    probe_count: usize,
}

/// The pixel programs [`Programs::replace_core`] replaces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Core {
    /// The colour transform's ([`COLOUR_PIXEL_CORE`]), flat and Gouraud.
    Colour,
    /// The modulated texture's ([`MODULATE_PIXEL_CORE`]).
    Modulate,
    /// A predicate scene's by a branch ([`PREDICATE_BRANCH_CORE`] and its test), flat and
    /// Gouraud.
    Branch(usse::Cond),
}

/// The most instructions a core of [`Programs::replace_core`] has.
const CORE_INSTRUCTIONS: usize = 32;

/// The most probes [`Programs::add_probes`] keeps.
pub const MAX_PROBES: usize = 192;
/// The most instructions a probe's code has.
const PROBE_INSTRUCTIONS: usize = 24;
/// The temporaries a probe may use: r0..r7 (with two primaries, as [`BITWISE_PRIMARIES`]).
const PROBE_TEMPS: u32 = 8;

/// A pixel program for `use_code` with `iterators`, as `PDSGeneratePixelShaderProgram` makes
/// it (under an emulator): the task control, then an FPU iterator a data word, padded to 16
/// bytes; in the code a DOUTI issue per iterator (0x07040c02, then 0x07041102 for the
/// second's word), each into the primaries after the one before, its size in words less one
/// at bits 4..5 (aui8LayerSize, as GLES sets it: 3 for the colour's four floats, 1 for the two
/// coordinates; with 0, one word each, the coordinates land a register late: measured).
fn pixel_program(a: &mut impl Allocator, use_code: &[u32], iterators: &[u32], temps: u32, primaries: u32) -> Result<PixelProgram, Error> {
    let code = sgx_mem::PLAIN;
    let pixel_use = a.alloc_words(PIXEL_USSE_HEAP, use_code, 16, code)?;
    let task = pixel_code(&pixel_use) | (temps + 3) >> 2 << 24;
    let (pds, data) = if let [first, second] = iterators {
        let words = [task, 6, 0, *first, *second, 0, 0, 0, 0x0700_01B5, 0x0704_0C32, 0x0704_1112, 0xAF00_0000];
        (a.alloc_words(PDS_PIXEL_HEAP, &words, 16, code)?, 32)
    } else {
        let words = [task, 6, 0, iterators[0], 0x0700_01B5, 0x0704_0C02, 0xAF00_0000];
        (a.alloc_words(PDS_PIXEL_HEAP, &words, 16, code)?, 16)
    };
    Ok(PixelProgram { pds, data, primaries, temps })
}

impl Programs {
    /// Puts every program in `memory` (pages that must outlive every scene built with it).
    pub fn new(memory: &mut Memory) -> Result<Programs, Error> {
        let a = &mut Packed::new(memory);
        let code = sgx_mem::PLAIN;
        let dummy_fragment = a.alloc_words(PIXEL_USSE_HEAP, &NOP_END, 8, code)?;
        let dummy_pixel = pixel_code(&dummy_fragment);
        let secondary = a.alloc_words(PDS_PIXEL_HEAP, &[dummy_pixel, 0, 0, 0, 0x0700_01A5, 0xAF00_0000], 16, code)?;
        let dummy = a.alloc_words(VERTEX_USSE_HEAP, &NOP_END, 8, code)?;
        let dummy_vertex = vertex_code(&dummy);
        let terminate_use = a.alloc_words(
            VERTEX_USSE_HEAP,
            &[0x0000_0000, 0xFA44_0700, 0xA000_0000, 0x50A1_1009, 0xA020_0000, 0xFB2F_4000],
            8,
            code,
        )?;
        let sa_update = a.alloc_words(PDS_VERTEX_HEAP, &[dummy_vertex, 0, 0, 0, 0x0700_01A5, 0xAF00_0000], 16, code)?;
        let pt_off = a.alloc_words(PIXEL_USSE_HEAP, &NOP_END, 8, code)?;
        let bg_use = a.alloc_words(PIXEL_USSE_HEAP, &[PHAS[0], PHAS[1], 0xA000_0000, 0x50A5_0009], 8, code)?;

        // The clear's (colour mask 0xf, the colour iterated packed), the colour transform's
        // (iterated as four floats), the texture's (the coordinates as floats), the modulated
        // texture's (the colour and the coordinates).
        let (flat, gouraud) = (Shading::Flat.iterator(), Shading::Gouraud.iterator());
        let first = pixel_program(a, &CLEAR_PIXEL_CODE, &[flat], 0, 1)?;
        let mut pixel = [first; PIXEL_KINDS];
        pixel[1] = pixel_program(a, &CLEAR_PIXEL_CODE, &[gouraud], 0, 1)?;
        pixel[2] = pixel_program(a, &colour_pixel_code(), &[flat | FLOAT_ITERATION], COLOUR_TEMPS, 4)?;
        pixel[3] = pixel_program(a, &colour_pixel_code(), &[gouraud | FLOAT_ITERATION], COLOUR_TEMPS, 4)?;
        pixel[4] = pixel_program(a, &texture_pixel_code(), &[TEXCOORD0_ITERATOR], TEXTURE_TEMPS, 2)?;
        pixel[5] = pixel_program(a, &modulate_pixel_code(), &MODULATE_ITERATORS, MODULATE_TEMPS, 6)?;
        let mut vertex = [secondary; 6];
        for (slot, kind) in vertex.iter_mut().zip(VertexKind::ALL) {
            let (program, len) = vertex_program(kind);
            *slot = a.alloc_words(VERTEX_USSE_HEAP, &program[..len], 16, code)?;
        }
        let mut emit = [secondary; 16];
        for (count, slot) in (1..).zip(emit.iter_mut()) {
            *slot = a.alloc_words(VERTEX_USSE_HEAP, &state_emit_code(count), 8, code)?;
        }
        // A predicate's, last. Allocated before the vertex programs and the state emits, the
        // animation (which uses none of them) rendered 4 % slower; last, 1.6 % (measured
        // against the build without them; why, not known).
        for (k, cond) in usse::Cond::ALL.into_iter().enumerate() {
            for branch in [false, true] {
                let (words, n) = predicate_pixel_code(Predicate { cond, branch });
                let at = 6 + 4 * k + 2 * branch as usize;
                pixel[at] = pixel_program(a, &words[..n], &[flat | FLOAT_ITERATION], 0, 4)?;
                pixel[at + 1] = pixel_program(a, &words[..n], &[gouraud | FLOAT_ITERATION], 0, 4)?;
            }
        }
        // The bitwise instructions': the colour packed, as the clear's.
        let words = bitwise_pixel_code();
        let at = 6 + 4 * usse::Cond::ALL.len();
        pixel[at] = pixel_program(a, &words, &[flat], BITWISE_TEMPS, BITWISE_PRIMARIES)?;
        pixel[at + 1] = pixel_program(a, &words, &[gouraud], BITWISE_TEMPS, BITWISE_PRIMARIES)?;
        // The integer instructions'.
        let words = integer_pixel_code();
        let at = 8 + 4 * usse::Cond::ALL.len();
        pixel[at] = pixel_program(a, &words, &[flat], INTEGER_TEMPS, BITWISE_PRIMARIES)?;
        pixel[at + 1] = pixel_program(a, &words, &[gouraud], INTEGER_TEMPS, BITWISE_PRIMARIES)?;
        Ok(Programs { dummy_pixel, dummy_vertex, secondary, terminate_use, sa_update, pt_off, bg_use, pixel, vertex, emit, probes: [first; MAX_PROBES], probe_count: 0 })
    }

    /// Replaces the pixel programs of `kind` with `core` (USSE words, `temps` temporaries) after
    /// `phas`, and the clear's `mov o0, pa0` after it: the same inputs (the iterated colour as
    /// four floats in pa0..pa3; with the texture its coordinates in pa4, pa5 and the TAG state
    /// in sa0..sa3; the transform's uniforms in sa0..sa7), the packed result in pa0. In
    /// `memory` (pages that must outlive every scene drawing them).
    pub fn replace_core(&mut self, memory: &mut Memory, kind: Core, core: &[u32], temps: u32) -> Result<(), Error> {
        let mut code = [0; 2 * CORE_INSTRUCTIONS + 4];
        if core.len() > 2 * CORE_INSTRUCTIONS || core.len() % 2 != 0 {
            return Err(Error::Probe);
        }
        let n = core.len();
        code[..2].copy_from_slice(&PHAS);
        code[2..2 + n].copy_from_slice(core);
        code[2 + n..4 + n].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
        let code = &code[..4 + n];
        let a = &mut Packed::new(memory);
        let (flat, gouraud) = (Shading::Flat.iterator(), Shading::Gouraud.iterator());
        match kind {
            Core::Colour => {
                self.pixel[2] = pixel_program(a, code, &[flat | FLOAT_ITERATION], temps, 4)?;
                self.pixel[3] = pixel_program(a, code, &[gouraud | FLOAT_ITERATION], temps, 4)?;
            }
            Core::Modulate => self.pixel[5] = pixel_program(a, code, &MODULATE_ITERATORS, temps, 6)?,
            Core::Branch(cond) => {
                let k = usse::Cond::ALL.iter().position(|&c| c == cond).unwrap_or(0);
                self.pixel[6 + 4 * k + 2] = pixel_program(a, code, &[flat | FLOAT_ITERATION], temps, 4)?;
                self.pixel[6 + 4 * k + 3] = pixel_program(a, code, &[gouraud | FLOAT_ITERATION], temps, 4)?;
            }
        }
        Ok(())
    }

    /// Adds a probe for each of `cores` (USSE text: constants into r0..r7, the result into
    /// pa0), in `memory` (pages that must outlive every scene drawing them): `phas`, the core,
    /// the clear's `mov o0, pa0`. The first is [`OwnPixel::Probe`] of the count before.
    pub fn add_probes(&mut self, memory: &mut Memory, cores: &[&str]) -> Result<(), Error> {
        if self.probe_count + cores.len() > MAX_PROBES {
            return Err(Error::Probe);
        }
        let a = &mut Packed::new(memory);
        let flat = Shading::Flat.iterator();
        for core in cores {
            let mut code = [0; 2 * PROBE_INSTRUCTIONS + 4];
            code[..2].copy_from_slice(&PHAS);
            let n = usse::assemble(core, &mut code[2..2 + 2 * PROBE_INSTRUCTIONS]).map_err(|_| Error::Probe)?;
            code[2 + n..4 + n].copy_from_slice(&CLEAR_PIXEL_CODE[2..]);
            self.probes[self.probe_count] = pixel_program(a, &code[..4 + n], &[flat], PROBE_TEMPS, BITWISE_PRIMARIES)?;
            self.probe_count += 1;
        }
        Ok(())
    }
}

/// Where and over what scenes render: the end-of-tile pixel event that writes each tile to the
/// destination through the PBE, the background object that takes each pixel from the source
/// through the TAG, and the terminate's state for the target's tiles. The same for every frame
/// into one destination from one source, so made once ([`Output::new`]).
pub struct Output {
    /// The pixel event PDS program (`ui32EDMPixelPDSAddr`).
    pub pixel_event: Buffer,
    /// The background object's PDS state (`aui32SpecObject`).
    pub spec_object: [u32; 3],
    /// The end-of-tile USSE program, with the PBE emit state.
    pub end_of_tile: Buffer,
    /// The background object's pixel PDS program (with the TAG state).
    pub background: Buffer,
    /// The VDM stream's end: secondary attribute update, dummy state, terminate.
    terminate: [u32; 11],
}

/// The USSE attribute registers of the core (`ui32NumUSEAttributeRegisters`,
/// docs/gpu-srvinit.md).
const ATTRIBUTE_REGISTERS: u32 = 0x8C0;

/// `CalculatePixelDMSInfo` for a pixel program with `primaries` primary attributes,
/// `temps` temporaries and `secondaries` secondary attributes, one sample a pixel, no extra
/// output buffers: `libGLESv2`'s arithmetic as it is (checked against it under an emulator,
/// docs/gpu-render.md). The pixel's registers in 4-register units at bit 27, the pixels a
/// USSE task takes at bit 22 (16 as 0), the secondaries in 32-register units at bit 17, the
/// blocks a task's pixels go in, − 1, at bit 15.
pub const fn pixel_dms(primaries: u32, temps: u32, secondaries: u32) -> u32 {
    let size = (primaries + temps + 3) & !3;
    let sa_chunks = (secondaries + 31) >> 5;
    let (per_block, instances) = if size == 0 {
        (4, 16)
    } else {
        let bytes = size * 4;
        let chunks = (ATTRIBUTE_REGISTERS >> 5).wrapping_sub(16).wrapping_sub(sa_chunks);
        let thirds = chunks.wrapping_add(2) / 3;
        let per_block = if thirds << 5 < size << 4 { (thirds << 5) / bytes } else { 4 };
        let blocks = (bytes.wrapping_mul(per_block) + 31) >> 5;
        let rest = chunks.wrapping_sub(blocks.wrapping_mul(2)).wrapping_add(2);
        let mut n = per_block.wrapping_mul(rest / blocks) + ((rest % blocks) << 5) / bytes;
        let limit = (chunks & 0x7FF_FFFF) * 8;
        let mut clamp = true;
        if limit <= bytes.wrapping_mul(n) && bytes.wrapping_mul(n) != limit {
            if limit <= bytes {
                n = 1;
                clamp = false;
            } else {
                n = limit / bytes;
            }
        }
        if clamp && n > 15 {
            n = 16;
        }
        (per_block, n)
    };
    let instances = if instances > per_block << 2 { per_block << 2 } else { instances };
    sa_chunks << 17 | (size >> 2) << 27 | per_block.wrapping_sub(1) << 15 | (instances & 0xF) << 22
}

/// The PDS state words that name a pixel program (primary) and its secondary program
/// (`aui32SpecObject`, the MTE state's PDS words): each address shifted right by 4 with its
/// data size in 16-byte units at bit 27, which of them lie in the upper half of the address
/// space, and the DMS info of the program ([`pixel_dms`]).
fn pds_state(secondary: &Buffer, secondary_data: u32, primary: &Buffer, primary_data: u32, dms: u32) -> [u32; 3] {
    let data_size = |bytes: u32| (bytes >> 4) << 27;
    let high = |address: u32| address >= 0x8000_0000;
    [
        (secondary.va & 0x7FFF_FFFF) >> 4 | data_size(secondary_data),
        dms | (if high(secondary.va) { 0x4000 } else { 0 }) | if high(primary.va) { 0x2000 } else { 0 },
        (primary.va & 0x7FFF_FFFF) >> 4 | data_size(primary_data),
    ]
}

/// The VDM words that draw `mesh`, before the terminate: the MTE state update and the
/// primitive block (`SendClearPrims`, `WriteMTEStateCopyPrograms`, `SetupStateUpdate`,
/// `SetupVerticesAndShaderForClear`, `GLES2EmitState`), and before them the vertex secondary
/// update that loads the vertex program's uniforms, if it has any. The code comes from
/// `programs`; what is the mesh's own (its state, the PDS programs that name it, its vertices,
/// indices and uniforms, a texture's secondary program) from `alloc`. Returns the words and how
/// many there are.
fn mesh_stream(alloc: &mut impl Allocator, programs: &Programs, mesh: &Mesh) -> Result<([u32; MESH_STREAM_WORDS], usize), Error> {
    let code = sgx_mem::PLAIN;
    let primaries = match (&mesh.layout, &mesh.vertex) {
        (Some(layout), Some(_)) => layout.check().ok_or(Error::Vertex)?,
        (Some(_), None) => return Err(Error::Vertex),
        (None, _) => VERTEX_PRIMARIES,
    };
    let index_count = match &mesh.buffers {
        Some(b) => {
            if mesh.layout.is_none_or(|l| l.stride != b.vertices.stride) {
                return Err(Error::Vertex);
            }
            if b.indices.max as u32 >= b.vertices.count {
                return Err(Error::Indices);
            }
            b.indices.count as usize
        }
        None => {
            let index_count = mesh.indices.len();
            let vertex_count = mesh.layout.map_or(mesh.vertices.len(), |l| l.count());
            if index_count == 0
                || !index_count.is_multiple_of(3)
                || index_count > MAX_INDICES
                || mesh.indices.iter().any(|&i| i as usize >= vertex_count)
            {
                return Err(Error::Indices);
            }
            index_count
        }
    };

    // The pixel side: the program of the mesh's kind, and its secondary program: the dummy,
    // or with a texture one of the mesh's own that puts the TAG state in, or with a colour
    // transform one that loads its values as uniforms.
    let (mut secondary, mut secondary_data, mut secondaries) = (programs.secondary, 16, 0);
    if let Some(own) = &mesh.pixel {
        // The textures' states, then the uniforms, by one DMA burst.
        let n = 4 * own.textures.len() + own.uniforms.len();
        if mesh.vertex.is_none() || n > MAX_UNIFORMS {
            return Err(Error::Pixel);
        }
        if n > 0 {
            let mut words = [0; MAX_UNIFORMS];
            for (slot, texture) in words.chunks_mut(4).zip(own.textures) {
                slot.copy_from_slice(&texture.tag_words());
            }
            words[4 * own.textures.len()..n].copy_from_slice(own.uniforms);
            (secondary, secondary_data) = uniforms(alloc, PDS_PIXEL_HEAP, &words[..n], programs.dummy_pixel)?;
            secondaries = n as u32;
        }
    } else if let Some(texture) = &mesh.texture {
        let (program, size) = texture_secondary_program(programs.dummy_pixel, &tag_state(texture));
        secondary = alloc.alloc_words(PDS_PIXEL_HEAP, &program, 16, code)?;
        (secondary_data, secondaries) = (size, 4);
    } else if let Some(c) = &mesh.colour {
        (secondary, secondary_data) = uniforms(alloc, PDS_PIXEL_HEAP, &c.uniforms(), programs.dummy_pixel)?;
        secondaries = COLOUR_SECONDARIES;
    }
    let pixel = match mesh.own {
        _ if mesh.pixel.is_some() => &mesh.pixel.as_ref().expect("checked").shader.program,
        Some(OwnPixel::Probe(k)) => programs.probes.get(k as usize).filter(|_| (k as usize) < programs.probe_count).ok_or(Error::Probe)?,
        _ => &programs.pixel[pixel_kind(mesh)],
    };
    let pds = pds_state(&secondary, secondary_data, &pixel.pds, pixel.data, pixel_dms(pixel.primaries, pixel.temps, secondaries));

    let (words, count) = mte_state(mesh, &pds);
    let (outputs, _) = selects(mesh);
    let state = alloc.alloc_words(PDS_VERTEX_HEAP, &words[..count as usize], 16, code)?;
    // Copied into the MTE by a PDS program that DMAs the words into the primary attributes
    // (EncodeDmaBurst: address, count − 1 | destination << 8) and the state emit program.
    let emit = &programs.emit[count as usize - 1];
    let copy = alloc.alloc_words(
        PDS_VERTEX_HEAP,
        &[state.va, count - 1, 0, 0, vertex_code(emit), 0, 0, 0, 0x0701_8113, 0x0704_01A5, 0xAF00_0000],
        16,
        code,
    )?;

    // The vertices: x, y, z, colour, u, v; 24 bytes each (or the layout's words, or the
    // buffers' as they are). The indices, 16 bits, two a word.
    let (vertices, stride) = if let Some(b) = &mesh.buffers {
        (b.vertices.buffer, 4 * b.vertices.stride)
    } else if let Some(layout) = &mesh.layout {
        let words = &layout.words[..layout.count() * layout.stride as usize];
        (alloc.alloc_words(GENERAL_HEAP, words, 16, sgx_mem::PLAIN)?, 4 * layout.stride)
    } else {
        let vertices = alloc.alloc(GENERAL_HEAP, VERTEX_SIZE * mesh.vertices.len() as u32, 16, sgx_mem::PLAIN)?;
        for (i, v) in mesh.vertices.iter().enumerate() {
            let words = [v.x.to_bits(), v.y.to_bits(), v.z.to_bits(), v.colour, v.u.to_bits(), v.v.to_bits()];
            vertices.write_words(VERTEX_SIZE * i as u32, &words);
        }
        (vertices, VERTEX_SIZE)
    };
    let indices = match &mesh.buffers {
        Some(b) => b.indices.buffer,
        None => index_words(alloc, mesh.indices)?,
    };

    // The PDS program that DMAs each vertex (one stream, stride 24, one element of 24 bytes to
    // attribute 0; or the layout's elements) and starts the vertex program ([`vertex_pds`]). With a transform or a vertex
    // program of our own, its temporaries go in the task control word (`(temps + 3) >> 2 << 24`,
    // WritePDSVertexShaderProgramWithVAO), its uniforms in the vertex secondary attributes,
    // loaded by a secondary update in the VDM stream before the primitive block
    // (SetupStateUpdate without an MTE state: 0xe100, the secondaries in 4-register units).
    let mut sa_update = None;
    let mut temps = 0;
    let mut use_code = &programs.vertex[VertexKind::of(mesh)];
    let transform = mesh.transform.map(|t| t.uniforms());
    let words = match (&mesh.vertex, &transform) {
        (Some(_), Some(_)) => return Err(Error::Vertex),
        (Some(own), None) => {
            (use_code, temps) = (&own.program.code, own.program.temps);
            own.uniforms
        }
        (None, Some(words)) => {
            temps = TRANSFORM_TEMPS;
            &words[..]
        }
        (None, None) => &[],
    };
    if words.len() > MAX_UNIFORMS {
        return Err(Error::Vertex);
    }
    if !words.is_empty() {
        let (program, data) = uniforms(alloc, PDS_VERTEX_HEAP, words, programs.dummy_vertex)?;
        sa_update = Some([program.va >> 4 | 0x4000_0000, data_size(data) | 0xE100 | (words.len() as u32 + 3) >> 2]);
    }
    let task = vertex_code(use_code) | (temps + 3) >> 2 << 24;
    const WHOLE: [Element; 1] = [Element { offset: 0, size: VERTEX_PRIMARIES, register: 0 }];
    let elements = mesh.layout.map_or(&WHOLE[..], |l| l.elements);
    let (words, len, pds_data) = vertex_pds(vertices.va, stride, elements, task);
    let vertex = alloc.alloc_words(PDS_VERTEX_HEAP, &words[..len], 16, code)?;

    let mut stream = [0; MESH_STREAM_WORDS];
    let mut n = 0;
    if let Some(update) = sa_update {
        stream[..2].copy_from_slice(&update);
        n = 2;
    }
    stream[n..n + 8].copy_from_slice(&[
        // State update: the MTE state copy on USE pipe 0, its attributes in 4-word units.
        copy.va >> 4 | 0x4000_0000,
        data_size(32) | 0x0202_2200 | (count + 3) >> 2,
        // Primitive block (GLES2EmitState): the index count, a triangle list (VDM primitive
        // type 0), 16-bit indices, the vertex PDS program.
        0x81C0_0000 | index_count as u32,
        indices.va & !1,
        0x7000_0000,
        0x003F_FFFF,
        vertex.va >> 4 | 0x7000_0000,
        pds_data >> 4 | dms_word5(primaries, temps, outputs >> 24),
    ]);
    Ok((stream, n + 8))
}

/// The most VDM words [`mesh_stream`] gives a mesh: a vertex secondary update, the MTE state
/// update, the primitive block.
const MESH_STREAM_WORDS: usize = 10;

/// A PDS program's data size, in 16-byte units at bit 27 of a VDM state word.
const fn data_size(bytes: u32) -> u32 {
    (bytes >> 4) << 27
}

/// `WritePBEEmitState` for `destination`: e0 to e5, and the sideband word.
fn pbe_state(destination: &Surface) -> ([u32; 6], u32) {
    let format = 0x0010_0000; // asSGXPixelFormat[XRGB8888].ui32PBEFormat
    let not_z_only = 0x1_0000;
    let strided = 0;
    let stride_pixels = destination.stride / 4;
    (
        [
            format | not_z_only | strided,
            destination.va & !3,
            (stride_pixels - 1) >> 1,
            0,
            0,
            (destination.width - 1) | (destination.height - 1) << 12,
        ],
        4, // no scaling, the 4 GLES always sets, no dither, no gamma
    )
}

/// `WriteEndOfTileUSSECode`: the PBE state loaded into registers 0..5, then the emit.
fn end_of_tile_code(state: &[u32; 6], sideband: u32) -> [u32; 16] {
    let mut code = [0; 16];
    code[..2].copy_from_slice(&PHAS);
    for (i, &value) in state.iter().enumerate() {
        code[2 + 2 * i..4 + 2 * i].copy_from_slice(&limm(i as u32, value));
    }
    code[14] = (sideband & 0x3F) << 22 | 0x0020_0082;
    code[15] = (sideband & 0x3000) << 10 | ((sideband >> 3) & 0x1F8) | 0xFB24_0000;
    code
}

/// The TAG's state words for sampling `source` (strided, XRGB8888, no rotation), as
/// `SetupBGObject` builds them.
fn tag_state(source: &Surface) -> [u32; 4] {
    Texture::surface(source).tag_words()
}

/// A texel format the TAG reads, as `libGLESv2` sets it up (`asSGXPixelFormat`'s TAG words,
/// the shader patcher's `SetDefaultTextureControlWords`): the chunk format at bits 24–28 of
/// TAG word 1, and the swizzle at bits 28–30 of word 3 that brings the channels into red,
/// green, blue, alpha order in the sampled word (byte 0 red). A sample gives one word, four
/// bytes, whatever the texel's size: the TAG widens 16-bit texels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TexelFormat {
    /// 4 bytes, red, green, blue, alpha in memory (GL's `GL_RGBA`/`GL_UNSIGNED_BYTE`;
    /// `R8G8B8A8`, `PVRSRV_PIXEL_FORMAT_ABGR8888`): chunk 0x0c, swizzle 0.
    Rgba8888,
    /// 4 bytes, blue, green, red, alpha in memory (a word 0xAARRGGBB; `B8G8R8A8`,
    /// `PVRSRV_PIXEL_FORMAT_ARGB8888`): chunk 0x0c, swizzle 1.
    Bgra8888,
    /// A word 0x00RRGGBB, alpha 1 (`XRGB8888`) as the background object samples it
    /// (`SetupBGObject`): chunk 0x0c, swizzle 5, word 3 without 0x2000.
    Xrgb8888,
    /// 2 bytes, red in bits 11–15, green 5–10, blue 0–4 (GL's `GL_UNSIGNED_SHORT_5_6_5`;
    /// `R5G6B5`): chunk 0x05, swizzle 1.
    Rgb565,
    /// 2 bytes, alpha in bit 15, red 10–14, green 5–9, blue 0–4 (`A1R5G5B5`): chunk 0x04,
    /// swizzle 1.
    Argb1555,
    /// 2 bytes, alpha in bits 12–15, red 8–11, green 4–7, blue 0–3 (`A4R4G4B4`): chunk 0x02,
    /// swizzle 1.
    Argb4444,
}

impl TexelFormat {
    /// Bytes a texel.
    pub const fn bytes(self) -> u32 {
        match self {
            TexelFormat::Rgba8888 | TexelFormat::Bgra8888 | TexelFormat::Xrgb8888 => 4,
            _ => 2,
        }
    }

    /// The chunk format (TAG word 1) and word 3.
    const fn words(self) -> (u32, u32) {
        match self {
            TexelFormat::Rgba8888 => (0x0C00_0000, 0x2000),
            TexelFormat::Bgra8888 => (0x0C00_0000, 0x1000_2000),
            TexelFormat::Xrgb8888 => (0x0C00_0000, 0x5000_0000),
            TexelFormat::Rgb565 => (0x0500_0000, 0x1000_2000),
            TexelFormat::Argb1555 => (0x0400_0000, 0x1000_2000),
            TexelFormat::Argb4444 => (0x0200_0000, 0x1000_2000),
        }
    }
}

/// How a texture's texels lie in memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TexelLayout {
    /// Twiddled (TAG type 0): both sides powers of two, each texel at [`twiddled`] of its
    /// coordinates. With a mip filter, every level down to 1 × 1 (the TAG is not told how
    /// many; GL's complete texture), each after the one before ([`level_offset`]).
    Twiddled,
    /// Lines `stride` bytes apart (a multiple of 4: the TAG takes it in words; TAG type 6,
    /// 0xc0000000): any size, one level. The stride takes the bits of word 0 the min filter's
    /// would (`SetupBGObject`, `SetupEGLImageArbitraryStride`), so the min filter is nearest.
    Strided {
        /// Bytes from one line to the next.
        stride: u32,
    },
}

/// A texture filter (`GL_NEAREST`, `GL_LINEAR`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Filter {
    /// The texel the coordinates fall in.
    Nearest,
    /// The four nearest, weighted (between levels: the two nearest).
    Linear,
}

/// A wrap mode (`glTexParameter`'s `GL_TEXTURE_WRAP_S`/`_T`), as `TexParameterfv` sets it in
/// word 0: S at bits 6–8, T at bits 3–5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wrap {
    /// `GL_REPEAT`: 0.
    Repeat = 0,
    /// `GL_MIRRORED_REPEAT`: 1.
    MirroredRepeat = 1,
    /// `GL_CLAMP_TO_EDGE`: 2.
    ClampToEdge = 2,
}

/// A texture in GPU memory and how it is sampled: the four TAG words `libGLESv2` puts in the
/// secondary attributes for it (`SetupTextureState`, `IsTextureConsistent`, `TexParameterfv`).
///
/// Measured: every format, both layouts and the wrap modes texel exact; the filters exact
/// against a model of weights in 64ths of a texel (each line blended and rounded, then the
/// two), mip levels blended in 64ths. With a mip filter the TAG takes the level from the
/// coordinates of the 2 × 2 pixels around, so the program must run the sample (and what
/// gives its coordinates) for every instance: with `.skipinv` the render hangs. The shader
/// compiler drops `.skipinv` up to its last sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Texture {
    /// Device virtual address of level 0's first texel.
    pub va: u32,
    /// Texels across (level 0).
    pub width: u32,
    /// Texels down.
    pub height: u32,
    /// The texels' format.
    pub format: TexelFormat,
    /// Where they lie.
    pub layout: TexelLayout,
    /// The filter when a texel covers more than a pixel (`GL_TEXTURE_MAG_FILTER`).
    pub mag: Filter,
    /// When less (`GL_TEXTURE_MIN_FILTER`), within a level.
    pub min: Filter,
    /// Between mip levels: none (level 0 only), the nearest level, or the two nearest blended.
    pub mip: Option<Filter>,
    /// Across.
    pub wrap_s: Wrap,
    /// Down.
    pub wrap_t: Wrap,
}

impl Texture {
    /// `surface` as the background object samples it: XRGB8888, strided, nearest, clamped.
    pub const fn surface(surface: &Surface) -> Texture {
        Texture {
            va: surface.va,
            width: surface.width,
            height: surface.height,
            format: TexelFormat::Xrgb8888,
            layout: TexelLayout::Strided { stride: surface.stride },
            mag: Filter::Nearest,
            min: Filter::Nearest,
            mip: None,
            wrap_s: Wrap::ClampToEdge,
            wrap_t: Wrap::ClampToEdge,
        }
    }

    /// Bytes from level 0's start to level `level`'s.
    pub fn level_offset(&self, level: u32) -> u32 {
        level_offset(level, self.width, self.height) * self.format.bytes()
    }

    /// The TAG words. Word 0: the wrap modes (S × 0x40, T × 8), the mag filter (0x1000), the
    /// min filter (0x400) and the mip filter (0x200, the nearest level 0x180000, none
    /// 0x1e0000: `TexParameterfv`'s values), 0x07e00000 (`SetupTextureState`); strided, the
    /// stride's bits in place of 0x200..0x800 and 0x20000..0x4000000 (and 2, 4), as the
    /// background object's. Word 1: the type (twiddled 0, strided 0xc0000000), the chunk
    /// format, (width − 1) << 12, height − 1. Word 2: the address. Word 3: the swizzle, 0x2000.
    pub fn tag_words(&self) -> [u32; 4] {
        let (chunk, word3) = self.format.words();
        let mip = match self.mip {
            None => 0x1E_0000,
            Some(Filter::Nearest) => 0x18_0000,
            Some(Filter::Linear) => 0x18_0200,
        };
        let filters = mip | (self.min == Filter::Linear) as u32 * 0x400 | (self.mag == Filter::Linear) as u32 * 0x1000;
        let wrap = (self.wrap_s as u32) << 6 | (self.wrap_t as u32) << 3;
        let size = (self.width - 1) << 12 | (self.height - 1);
        match self.layout {
            TexelLayout::Twiddled => [wrap | filters | 0x07E0_0000, chunk | size, self.va & !3, word3],
            TexelLayout::Strided { stride } => {
                let s = stride / 4 - 1;
                let word0 = (wrap | filters | 0x07E0_0000) & 0xF801_F1F9
                    | (s << 9 & 0xE00)
                    | (s << 14 & 0x07FE_0000)
                    | (s >> 12 & 6);
                [word0, 0xC000_0000 | chunk | size, self.va & !3, word3]
            }
        }
    }
}

/// The twiddled index of texel (`x`, `y`) in a texture `width` × `height` (powers of two), as
/// `getTwiddledAddress` makes it: the coordinates' bits interleaved from the lowest, y's
/// below x's, while both sides have bits left; then the longer side's alone.
pub fn twiddled(x: u32, y: u32, width: u32, height: u32) -> u32 {
    let (mut wbits, mut hbits) = (width.trailing_zeros(), height.trailing_zeros());
    let (mut index, mut shift, mut bit) = (0, 0, 0);
    while wbits > 0 || hbits > 0 {
        if hbits > 0 {
            index |= (y >> bit & 1) << shift;
            shift += 1;
            hbits -= 1;
        }
        if wbits > 0 {
            index |= (x >> bit & 1) << shift;
            shift += 1;
            wbits -= 1;
        }
        bit += 1;
    }
    index
}

/// Texels from level 0's start to level `level`'s (`GetMipMapOffset`): the levels before it,
/// each half the one before on each side, at least 1.
pub fn level_offset(level: u32, width: u32, height: u32) -> u32 {
    let (mut w, mut h, mut offset) = (width, height, 0);
    for _ in 0..level {
        offset += w * h;
        w = (w / 2).max(1);
        h = (h / 2).max(1);
    }
    offset
}

impl Output {
    /// The output for scenes that copy `source` to `destination` (both `target`'s size) under
    /// their meshes, with `pixel_event` the template from `libsrv_um.so`, the programs from
    /// `programs`.
    pub fn new(
        alloc: &mut impl Allocator,
        programs: &Programs,
        target: &RenderTarget,
        source: &Surface,
        destination: &Surface,
        pixel_event: &[u8],
    ) -> Result<Output, Error> {
        Output::with_background(alloc, programs, target, &Texture::surface(source), destination, pixel_event)
    }

    /// As [`Output::new`], with `background` sampled under the meshes in the place of a
    /// surface: across the whole target, texture coordinates 0 to 1 (so a small texture is
    /// stretched over it, filtered as it says).
    pub fn with_background(
        alloc: &mut impl Allocator,
        programs: &Programs,
        target: &RenderTarget,
        background: &Texture,
        destination: &Surface,
        pixel_event: &[u8],
    ) -> Result<Output, Error> {
        if pixel_event.len() != PIXEL_EVENT_SIZE {
            return Err(Error::Template);
        }
        let code = sgx_mem::PLAIN;

        // The TA side: secondary attribute update, dummy state, terminate (OutputTerminateState).
        let region = target.tiling.screen_y_max | target.tiling.screen_x_max << 16;
        let state_program = |header: u32, region: u32| -> [u32; 16] {
            let mut p = [0; 16];
            p[0] = header;
            p[4] = region;
            p[5] = 0x100;
            p[8] = vertex_code(&programs.terminate_use);
            p[12..].copy_from_slice(&[0x0701_81A6, 0x0705_81A6, 0x0708_01A5, 0xAF00_0000]);
            p
        };
        let mut both = [0; 32];
        both[..16].copy_from_slice(&state_program(0x2000, region));
        both[16..].copy_from_slice(&state_program(0x800, 0));
        let states = alloc.alloc_words(PDS_VERTEX_HEAP, &both, 16, code)?;
        let terminate = states.va;
        let dummy = states.va + 64;
        let terminate = [
            programs.sa_update.va >> 4 | 0x4000_0000,
            data_size(16) | 0x0000_E100,
            dummy >> 4 | 0x4000_0000,
            data_size(48) | 0x0202_4201,
            dummy >> 4 | 0x4000_0000,
            data_size(48) | 0x0202_6201,
            dummy >> 4 | 0x4000_0000,
            data_size(48) | 0x0202_8201,
            terminate >> 4 | 0x6000_0000,
            data_size(48) | 0x0202_2201,
            0xC000_0000,
        ];

        // The pixel event: end of tile (emit the tile), end of render, PT off.
        let (state, sideband) = pbe_state(destination);
        let end_of_tile = alloc.alloc_words(PIXEL_USSE_HEAP, &end_of_tile_code(&state, sideband), 8, code)?;
        let mut eor_state = state;
        eor_state[4] = (state[4] & 0xFF00_0000) | 1;
        eor_state[5] = state[5] & 0xFF00_0000;
        let end_of_render = alloc.alloc_words(PIXEL_USSE_HEAP, &end_of_tile_code(&eor_state, sideband), 8, code)?;
        let event = alloc.alloc_blob(PDS_PIXEL_HEAP, pixel_event, 16, code)?;
        event.write_words(0, &[pixel_code(&end_of_tile), 0, pixel_code(&end_of_render), 0, pixel_code(&programs.pt_off), 0, 0]);
        event.write(9 * 4, 0x3_0000);

        // The background object: a pixel program that writes what the TAG samples from the
        // source, and the dummy secondary program before it.
        let tag = background.tag_words();
        let background = alloc.alloc_words(
            PDS_PIXEL_HEAP,
            &[pixel_code(&programs.bg_use), 10, 0, 0xF800, tag[0], tag[1], tag[2], tag[3], 0x0700_01B5, 0x0704_0C02, 0x0704_1004, 0xAF00_0000],
            16,
            code,
        )?;
        let spec_object = pds_state(&programs.secondary, 16, &background, 32, pixel_dms(4, 0, 0));

        Ok(Output { pixel_event: event, spec_object, end_of_tile, background, terminate })
    }
}

impl Scene {
    /// A frame that draws `meshes` in order (at most [`MAX_MESHES`]; a [`Triangle`] is drawn
    /// as [`Triangle::mesh`]) over `output`'s background, with `programs`' code: only what is
    /// the frame's own comes from `alloc` (with a [`Packed`], a page or two in each heap it
    /// uses).
    pub fn new(alloc: &mut impl Allocator, programs: &Programs, output: &Output, meshes: &[Mesh]) -> Result<Scene, Error> {
        if meshes.len() > MAX_MESHES {
            return Err(Error::TooManyMeshes);
        }
        let mut stream = [0; MESH_STREAM_WORDS * MAX_MESHES + 11];
        let mut len = 0;
        for mesh in meshes {
            let (words, n) = mesh_stream(alloc, programs, mesh)?;
            stream[len..len + n].copy_from_slice(&words[..n]);
            len += n;
        }
        stream[len..len + output.terminate.len()].copy_from_slice(&output.terminate);
        len += output.terminate.len();
        // Mapped bytes after the stream for the VDM's read-ahead ([`VDM_READ_AHEAD`]).
        let vdm = alloc.alloc(GENERAL_HEAP, 4 * len as u32 + VDM_READ_AHEAD, 16, sgx_mem::PLAIN)?;
        vdm.write_words(0, &stream[..len]);
        Ok(Scene {
            vdm,
            pixel_event: output.pixel_event,
            spec_object: output.spec_object,
            meshes: meshes.len(),
            skip_empty: false,
        })
    }
}

// ---------------------------------------------------------------------------------------
// The kick
// ---------------------------------------------------------------------------------------

/// A depth buffer: what the ISP keeps per pixel on chip, stored to memory at the end of a
/// render and loaded at the start of the next, so that depth carries across renders (a 32-bit
/// float a pixel over the surface rounded up to whole tiles, as `libGLESv2` lays out a depth
/// renderbuffer: its stencil follows at `width × height × 4` of the rounded size). The order of
/// the values in it is the ISP's.
pub struct DepthBuffer {
    /// The values.
    pub buffer: Buffer,
    /// Tiles across the surface (`ZLSCtl`'s extent).
    tiles_x: u32,
}

/// A depth buffer for `target` (general heap, cache consistent: the GPU's stores bypass its
/// system level cache).
pub fn create_depth(memory: &mut Memory, target: &RenderTarget) -> Result<DepthBuffer, Error> {
    let (width, height) = (target.width.next_multiple_of(32), target.height.next_multiple_of(32));
    let buffer = memory.alloc(GENERAL_HEAP, width * height * 4, 0x1000, sgx_mem::CONSISTENT)?;
    Ok(DepthBuffer { buffer, tiles_x: width / 32 })
}

/// What a render does with a [`DepthBuffer`].
#[derive(Clone, Copy)]
pub struct DepthPass<'a> {
    /// The buffer.
    pub buffer: &'a DepthBuffer,
    /// Whether the render starts from the depth stored in it (else from the background
    /// object's, `ISPBgObjDepth`); it stores its depth there at the end either way.
    pub load: bool,
}

impl DepthPass<'_> {
    /// `ISPZLSCtl` as `KEGLResizeRenderSurface` and `SetupZLSControlReg` set it for a depth
    /// buffer: the tiles across − 1 at bit 3, 0x111000, the depth store 0x40000 with its enable
    /// 4, and the depth load 0x4000 with its enable 2 once the buffer holds something (stencil:
    /// 0x20000 and 0x2000, with the same enables).
    fn zls_ctl(&self) -> u32 {
        (self.buffer.tiles_x - 1) << 3 | 0x11_1000 | 0x4_0004 | if self.load { 0x4002 } else { 0 }
    }
}

/// `SGXMKIF_CMDTA` without 3D register updates (0x518), as it goes into the TA CCB: rounded
/// up to 64.
const CMDTA_SIZE: u32 = 0x518;
const CMDTA_ROUNDED: u32 = CMDTA_SIZE.next_multiple_of(64);
/// Where `sShared` starts in it.
const SHARED: u32 = 0x50;

/// The kick flags `libGLESv2`'s `ScheduleTA` gives an end-of-frame kick with a known colour
/// space (0x0143022f), less the visibility test (0x20) and the TA/3D dependency sync object
/// (0x1400000): first kick of the render (4), render the scene (0x200), not TA only (1), not
/// aborted (2), a colour space (8), and 0x30000. Without 8, `SGXKickTA` sets render flag 0x10,
/// GLES's `bZOnlyRender`: measured, the tiles are then written with other values than the
/// pixel program's (768 of 1080×1920 pixels right).
pub const KICK_FLAGS: u32 = 0x0003_020F;

/// The status words the microkernel writes when the TA and when the 3D pass are done.
#[derive(Clone, Copy, Debug)]
pub struct Status {
    /// The word written at the end of the TA.
    pub ta: (u32, u32),
    /// The word written at the end of the 3D pass.
    pub render: (u32, u32),
}

/// What [`kick`] put where, for reporting.
#[derive(Clone, Copy, Debug)]
pub struct Kicked {
    /// The command's offset in the TA CCB.
    pub offset: u32,
    /// `ui32Flags`.
    pub flags: u32,
    /// `ui32RenderFlags`.
    pub render_flags: u32,
    /// The RT data rendered.
    pub rt_data: usize,
}

/// `SGXKickTA`, `SGXDoKickKM`: one render of `scene` into `target`, the whole scene in this
/// one kick. `status` is written by the microkernel at the end of the TA and of the render.
/// With `depth`, the render loads and stores its depth there (else it keeps it on chip only).
///
/// Up to [`RT_DATA`] renders of a target may be in flight: a kick while one renders lets the
/// TA of the next run beside the 3D pass of the one before, each in its own RT data and
/// render details. Each must then have its own status words and its own scene memory, kept
/// until its render is done. With [`RT_DATA`] in flight, [`Error::Busy`].
pub fn kick(
    uk: &Microkernel,
    context: &RenderContext,
    target: &RenderTarget,
    scene: &Scene,
    status: Status,
    depth: Option<DepthPass>,
) -> Result<Kicked, Error> {
    // With a depth buffer, ScheduleTA's 0x80000 (a depth load base is set; 0x100000 for a
    // stencil one): render flag 0x80, without which the microkernel neither loads nor stores
    // (measured: the buffer untouched, ZLSCtl and the bases set alone).
    let k = KICK_FLAGS | if depth.is_some() { 0x8_0000 } else { 0 };
    if target.in_flight() >= RT_DATA as u32 {
        return Err(Error::Busy);
    }
    let n = target.selected.get();
    let next = (n + 1) % RT_DATA;
    target.selected.set(next);
    let frame = target.frame.get();
    target.frame.set(frame + 1);
    let tiling = &target.tiling;

    // The render details: the 3D registers at the start of a render, a set of its own for
    // each render in flight.
    let d = &target.details[frame as usize % RENDER_DETAILS];
    // The depth load and store (SGXKickTA): the ZLS requests are made relative to the lowest
    // of the addresses, at 1 MiB; each base register is its address less that, and the
    // stencil's carry 1 for a separate stencil, even with no stencil (address 0).
    let (zls_ctl, z_address) = match &depth {
        Some(pass) => (pass.zls_ctl(), pass.buffer.buffer.va),
        None => (0, 0),
    };
    let zls_base = z_address & 0xFFF0_0000;
    let z_base = z_address.wrapping_sub(zls_base) & !0xF;
    let stencil_base = 0u32.wrapping_sub(zls_base) & !0xF | 1;
    // ISPIPFMisc: GLES's valid ID 0xF0000, and 0x100 to process the tiles no primitive
    // reaches (for the background object there) only without the depth load and store: with
    // them, on these three cores, one goes to tile (127, 127) and faults past the buffer
    // (measured), so as with GLES (which never sets it) those tiles are left alone.
    let ipf_misc = if depth.is_some() || scene.skip_empty { 0xF_0000 } else { 0xF_0100 };
    let regs: [(u32, u32); 34] = [
        (0x0C, PARAMETERS_HEAP & 0xFFF0_0000), // ui32BIF3DReqBase
        (0x10, zls_base),                      // ui32BIFZLSReqBase
        (0x14, 0x80),                          // ui32PixelBE: the kick's 0 | 0x80
        (0x18, ipf_misc),                      // ui32ISPIPFMisc: GLES valid ID, 0x100 process empty tiles
        (0x1C, 0),                             // ui323DAAMode
        (0x20, 0xE9),                          // ui32ISPDBias
        (0x24, 0),                             // ui324KRender
        (0x28, target.regions[n][0].va),       // aui32ISPRgnBase
        (0x2C, target.regions[n][1].va),
        (0x30, target.regions[n][2].va),
        (0x34, target.regions[n][0].size),     // ui32ISPRgn
        (0x38, tiling.mtile_stride),           // ui32ISPMTile
        (0x3C, tiling.mtile1()),               // ui32ISPMTile1
        (0x40, tiling.mtile2()),               // ui32ISPMTile2
        (0x44, 0),                             // ui32DoublePixelPartitions
        (0x48, 0),                             // ui32ISPOGLMode
        (0x4C, 0x1E3C_E508),                   // ui32ISPPerpendicular
        (0x50, 0x1E3C_E508),                   // ui32ISPCullValue
        (0x54, target.regions[next][0].va),    // aui32ZLSExtZRgnBase
        (0x58, target.regions[next][0].va),
        (0x5C, target.regions[next][0].va),
        (0x60, zls_ctl),                       // ui32ISPZLSCtl
        (0x64, z_base),                        // ui32ISPZLoadBase
        (0x68, z_base),                        // ui32ISPZStoreBase
        (0x6C, stencil_base),                  // ui32ISPStencilLoadBase: separate stencil
        (0x70, stencil_base),                  // ui32ISPStencilStoreBase
        (0x74, ONE),                           // ui32ISPBgObjDepth
        (0x78, 0x300),                         // ui32ISPBgObj
        (0x7C, target.bg_obj_ptr),             // ui32ISPBgObjTag
        (0x80, 0x188),                         // ui32ISPMultisampleCtl2
        (0x88, 0x40 << 4),                     // ui32ISPTAGCtrl: triangle split threshold 0x40
        (0x8C, 0x10),                          // ui32TSPConfig
        (0x90, scene.pixel_event.va),          // ui32EDMPixelPDSExec
        (0x94, 3),                             // ui32EDMPixelPDSData: 0x30 bytes >> 4
    ];
    for offset in (0..0x104).step_by(4) {
        d.write(offset, 0);
    }
    for (offset, value) in regs {
        d.write(offset, value);
    }
    d.write(0x98, 0x4000); // ui32EDMPixelPDSInfo
    d.write(0x100, 0); // ui32PDSPPState: a split threshold is set
    d.write(0x10C, target.rt_data_set.va); // sHWRTDataSetDevAddr
    d.write(0x110, target.rt_data(n)); // sHWRTDataDevAddr
    d.write(0x148, 0); // ui32VDMPIMStatus
    d.write_words(0x14C, &[0, 0, 0]); // ui32TEState
    d.write(0x16C, 0x0200_0000); // ui32NumPixelPartitions: none asked for

    // The command, in the TA CCB at the write offset.
    let write = context.ta_ccb_ctl.read(0);
    let read = context.ta_ccb_ctl.read(4);
    let free = (TA_CCB_SIZE - 1 + read - write) & (TA_CCB_SIZE - 1);
    if free <= CMDTA_ROUNDED {
        return Err(Error::TaCcbFull);
    }
    let ccb = &context.ta_ccb;
    for offset in (0..CMDTA_ROUNDED).step_by(4) {
        ccb.write(write + offset, 0);
    }
    let mut flags = 0;
    if k & 4 != 0 {
        flags |= 1; // new render details: the start of a render
    }
    if k & 0xA00 != 0 {
        flags |= 2; // the scene ends here (bLastInScene)
    }
    if k & 0x1_0000 != 0 {
        flags |= 0x40;
    }
    if k & 0x2_0000 != 0 {
        flags |= 0x20;
    }
    let mut render_flags = 0;
    if k & 0x8_0000 != 0 {
        render_flags |= 0x80; // a depth load base (SGXKickTA)
    }
    if k & 0x10_0000 != 0 {
        render_flags |= 0x100; // a stencil load base
    }
    if k & 2 == 0 {
        render_flags |= 1;
    }
    if k & 0x5008 != 8 {
        render_flags |= 0x10;
    }
    if k & 0xA00 != 0 {
        render_flags |= 0x400 | frame << 14;
    }
    let mut tepsg = if k & 0xA00 == 0 {
        0
    } else if k & 1 == 0 {
        0x80_0000
    } else {
        0x40_0000
    };
    if zls_ctl & 0x10_0000 != 0 {
        tepsg |= 0x200_0000;
    }
    let c = |offset: u32, value: u32| ccb.write(write + offset, value);
    c(0x000, CMDTA_ROUNDED); // ui32Size
    c(0x004, flags); // ui32Flags
    for (i, &word) in scene.spec_object.iter().enumerate() {
        c(0x008 + 4 * i as u32, word); // aui32SpecObject
    }
    c(0x014, 3 << 26); // ui32NumVertexPartitions
    c(0x018, 0x0C00_0000); // ui32SPMNumVertexPartitions
    c(0x01C, render_flags); // ui32RenderFlags
    c(0x020, frame); // ui32FrameNum
    c(0x024, context.pb_desc.va); // sHWPBDescDevVAddr
    c(0x038, d.va); // sHWRenderDetailsDevAddr
    c(0x03C, 0); // sHWDstSyncListDevAddr
    c(0x040, target.rt_data_set.va); // sHWRTDataSetDevAddr
    c(0x044, target.rt_data(n)); // sHWRTDataDevAddr
    c(0x048, 0); // ui32VisTestCount
    c(0x04C, 0); // ui32Num3DRegs
    // sShared: no syncs, one status word each for the TA and the render.
    c(SHARED + 0x004, 1); // ui32NumTAStatusVals
    c(SHARED + 0x008, 1); // ui32Num3DStatusVals
    c(SHARED + 0x348, status.ta.0); // sCtlTAStatusInfo[0]
    c(SHARED + 0x34C, status.ta.1);
    c(SHARED + 0x448, status.render.0); // sCtl3DStatusInfo[0]
    c(SHARED + 0x44C, status.render.1);
    // sTARegs.
    c(0x4B8, 0); // ui32TEAA
    c(0x4BC, tiling.mtile1()); // ui32TEMTile1
    c(0x4C0, tiling.mtile2()); // ui32TEMTile2
    c(0x4C4, tiling.screen_x_max | tiling.screen_y_max << 12); // ui32TEScreen
    c(0x4C8, tiling.mtile_stride); // ui32TEMTileStride
    c(0x4CC, tepsg); // ui32TEPSG
    c(0x4D0, scene.vdm.va); // ui32VDMCtrlStreamBase
    c(0x4D4, 0xA2); // ui32MTECtrl
    for core in 0..3 {
        c(0x4D8 + 4 * core as u32, target.regions[n][core].va); // aui32TEPSGRgnBase
        c(0x4E4 + 4 * core as u32, target.tails[core].va); // aui32TETPCBase
    }
    c(0x4F0, 0x3586_37BD); // ui32MTEWCompare: 1e-6
    c(0x4F4, 0x3586_37BD); // ui32MTEWClamp
    c(0x4F8, (target.width - 1) | (target.height - 1) << 12); // ui32MTEScreen
    c(0x4FC, 0); // ui32USELDRedirect
    c(0x500, 0); // ui32USESTRange
    c(0x504, PARAMETERS_HEAP & 0xFFF0_0000); // ui32BIFTAReqBase
    c(0x508, 0); // ui32MTEFixedPoint
    c(0x50C, 0); // ui32MTEMSCtrl
    barrier();
    c(SHARED, 1); // sShared.ui32CtrlFlags: SGXMKIF_CMDTA_CTRLFLAGS_READY, last
    barrier();

    // The pending count, the TA CCB's write offset, then the kernel CCB.
    target.pending.write(0, target.pending.read(0) + 1);
    context.ta_ccb_ctl.write(0, (write + CMDTA_ROUNDED) & (TA_CCB_SIZE - 1));
    barrier();
    uk.submit(Command::Ta, [0, context.hw.va, 0, 0, 0, 0])?;
    Ok(Kicked { offset: write, flags, render_flags, rt_data: n })
}

/// Waits until the word at byte `offset` of `status` reads `value` (a [`Status`] word the
/// microkernel writes), sleeping in `wfi` between looks; gives up after `timeout_us`. Returns
/// the microseconds waited, or `None` on the timeout.
///
/// The microkernel interrupts once a render is done (the SW event, `EVENT_STATUS` 0x4000, with
/// `ui32InterruptFlags` saying idle; measured: one interrupt a render), after it wrote the
/// status. So the GPU's interrupt must be registered and IRQs enabled; anything else that
/// interrupts (a timer tick) only makes it look again, and bounds how late a missed wake-up
/// is noticed, and the timeout checked.
pub fn wait(status: &Buffer, offset: u32, value: u32, timeout_us: u64) -> Option<u64> {
    let mct = super::mct::Mct::new();
    let begin = mct.micros();
    loop {
        // IRQs masked between the look and the `wfi`, so that an interrupt in between is
        // not taken before the sleep (it stays pending and ends the `wfi` at once).
        let done = crate::irq::without(|| {
            if status.read(offset) == value {
                return true;
            }
            crate::irq::wait();
            false
        });
        let waited = mct.micros() - begin;
        if done {
            return Some(waited);
        }
        if waited > timeout_us {
            return None;
        }
    }
}

/// How long [`destroy_target`] and [`destroy_context`] wait for each answer: the kernel's
/// `10 * MAX_HW_TIME_US`, 5 s.
const CLEANUP_TIMEOUT_US: u64 = 5_000_000;

/// `SGXRemoveRenderTarget`: the microkernel told to drop `target` (`PVRSRV_CLEANUPCMD_RT` for
/// its RT data set). No render of it may be pending. Its memory may be reused afterwards.
pub fn destroy_target(uk: &Microkernel, target: RenderTarget) -> Result<(), CleanupError> {
    uk.cleanup(Cleanup::RenderTarget, target.rt_data_set.va, CLEANUP_TIMEOUT_US)
}

/// `SGXDestroyRenderContext`: the microkernel told to drop `context` (`PVRSRV_CLEANUPCMD_RC`
/// for its HW render context), then its parameter buffer (`PVRSRV_CLEANUPCMD_PB`: it stops
/// taking it for its current one). Its targets first ([`destroy_target`]). Its memory may be
/// reused afterwards.
pub fn destroy_context(uk: &Microkernel, context: RenderContext) -> Result<(), CleanupError> {
    uk.cleanup(Cleanup::RenderContext, context.hw.va, CLEANUP_TIMEOUT_US)?;
    uk.cleanup(Cleanup::ParameterBuffer, context.pb_desc.va, CLEANUP_TIMEOUT_US)
}

/// Orders the CPU's writes to GPU memory before what follows.
fn barrier() {
    // SAFETY: a barrier only orders memory accesses.
    unsafe { core::arch::asm!("dsb sy", options(nostack, preserves_flags)) };
}
