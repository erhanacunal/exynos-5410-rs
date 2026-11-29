//! Loading and starting the SGX544MP3's microkernel: what `libsrv_init.so`'s `SGXInit` does
//! in userspace and the kernel's `SGXInitialise` after it, on bare metal.
//!
//! The programs are the stock firmware's (`tools/sgx_blobs.py` extracts them; they are not in
//! the repository), handed in as [`Blobs`]. [`load`] puts them in the kernel code heap,
//! allocates the microkernel's buffers in the kernel data heap, writes into them what
//! `SGXInit` writes (the PDS programs' data segments, the microkernel's load-immediate
//! patches, the TA/3D control block), and maps all of it in a [`Mmu`]. [`start`] then runs
//! init script part 2 and kicks the EDM, and [`Microkernel::init_status`] says whether the
//! microkernel reports itself initialised (`PVRSRV_USSE_EDM_INIT_COMPLETE`).
//!
//! Every offset, value and order here is read from `SGXInit` (with its DWARF names) and from
//! the kernel's `sgxinit.c` / `sgxpower.c`; `docs/gpu-srvinit.md` lists them. The buffers are
//! page-aligned each in their own pages, so that each page's flags are those of its buffer.
//!
//! The CPU reaches the buffers through the uncached view of DRAM
//! ([`mmu::DRAM_UNCACHED`](crate::mmu::DRAM_UNCACHED)) with the MMU on, and at their physical
//! addresses with it off, so nothing the GPU reads or writes sits in the CPU's caches.

use core::arch::asm;

use super::sgx::{self, CLOCK_HZ};
use super::sgx_mmu::{self, MapError, Mmu, PAGE_SIZE, PTE_CACHE_CONSISTENT, PTE_EDM_PROTECT, PTE_READ_ONLY};
use super::mct::Mct;
use crate::{mmu, soc};

/// `SGX_KERNEL_DATA_HEAP_BASE`.
pub const KERNEL_DATA_HEAP: u32 = 0xF400_0000;
/// The code base register the kernel code heap is reached through (`USE_CODE_BASE_15`).
const CODE_HEAP_INDEX: u32 = 15;

/// The stock programs, from `firmware/sgx/` (`tools/sgx_blobs.py`), each its symbol's bytes.
pub struct Blobs<'a> {
    /// `pbuKernelProgram`, 0x12120 bytes.
    pub kernel: &'a [u8],
    /// `pbSlaveuKernelProgram`.
    pub slave: &'a [u8],
    /// `g_pui32PDSUKERNEL_INIT_PRIM1`.
    pub init_prim1: &'a [u8],
    /// `g_pui32PDSUKERNEL_INIT_SEC`.
    pub init_sec: &'a [u8],
    /// `g_pui32PDSUKERNEL_INIT_PRIM2`.
    pub init_prim2: &'a [u8],
    /// `g_pui32PDSUKERNEL_EVENTS`.
    pub events: &'a [u8],
    /// `g_pui32PDSSLAVE_UKERNEL_EVENTS`.
    pub slave_events: &'a [u8],
    /// `g_pui32PDSUKERNEL_LB`.
    pub loopback: &'a [u8],
    /// `pbUSEProgramVDMContextStore`.
    pub vdm_store_use: &'a [u8],
    /// `g_pui32PDSVDMCONTEXT_STORE`.
    pub vdm_store_pds: &'a [u8],
    /// `pbUSEProgramTAStateRestore`.
    pub ta_restore_use: &'a [u8],
    /// `g_pui32PDSTASTATERESTORE`.
    pub ta_restore_pds: &'a [u8],
    /// `pbUSEProgramTASARestore`.
    pub sa_restore_use: &'a [u8],
    /// `g_pui32PDSTASARESTORE`.
    pub sa_restore_pds: &'a [u8],
    /// `aui32ClipperBugVDMStream`.
    pub clip_vdm: &'a [u8],
    /// `aui32ClipperBugPDSProgram`.
    pub clip_pds: &'a [u8],
    /// `pbuClipperBugUSEProgram`.
    pub clip_use: &'a [u8],
}

impl Blobs<'_> {
    /// Each blob's name and whether it has the size of the documented build.
    pub fn check(&self) -> [(&'static str, usize, bool); 17] {
        let item = |name, blob: &[u8], size| (name, blob.len(), blob.len() == size);
        [
            item("pbuKernelProgram", self.kernel, 0x12120),
            item("pbSlaveuKernelProgram", self.slave, 0x2BE0),
            item("INIT_PRIM1", self.init_prim1, 0x18),
            item("INIT_SEC", self.init_sec, 0x38),
            item("INIT_PRIM2", self.init_prim2, 0x18),
            item("UKERNEL_EVENTS", self.events, 0x134),
            item("SLAVE_UKERNEL_EVENTS", self.slave_events, 0x44),
            item("UKERNEL_LB", self.loopback, 0x9C),
            item("VDMContextStore USE", self.vdm_store_use, 0x120),
            item("VDMCONTEXT_STORE PDS", self.vdm_store_pds, 0x18),
            item("TAStateRestore USE", self.ta_restore_use, 0x78),
            item("TASTATERESTORE PDS", self.ta_restore_pds, 0x2C),
            item("TASARestore USE", self.sa_restore_use, 0x10),
            item("TASARESTORE PDS", self.sa_restore_pds, 0xAC),
            item("ClipperBug VDM", self.clip_vdm, 0x28),
            item("ClipperBug PDS", self.clip_pds, 0xF0),
            item("ClipperBug USE", self.clip_use, 0x140),
        ]
    }
}

/// What [`load`] can refuse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A blob of the wrong size: another build, whose offsets differ.
    Blob(&'static str),
    /// The physical region is used up.
    OutOfMemory,
    /// A heap's address range is used up.
    HeapFull,
    /// Mapping failed.
    Map(MapError),
    /// The region is not in DRAM's uncached view, or not on a page boundary.
    Region,
}

impl From<MapError> for Error {
    fn from(error: MapError) -> Self {
        Error::Map(error)
    }
}

/// A buffer in GPU memory: its device virtual address, and the CPU's view of it.
#[derive(Clone, Copy, Debug)]
pub struct Buffer {
    /// Device virtual address.
    pub va: u32,
    /// Physical address of its first page (the pages are physically contiguous).
    pub pa: u32,
    /// Bytes.
    pub size: u32,
}

impl Buffer {
    /// Where the CPU reaches it: DRAM's uncached view with the MMU on, the physical address
    /// with it off (then nothing is cached).
    fn cpu(&self) -> *mut u32 {
        let pa = self.pa as usize;
        let address = if mmu::is_enabled() { mmu::uncached(pa).expect("checked by load") } else { pa };
        address as *mut u32
    }

    /// Reads the word at byte `offset`.
    pub fn read(&self, offset: u32) -> u32 {
        assert!(offset + 4 <= self.size, "read past a buffer");
        // SAFETY: inside the buffer, in DRAM's uncached view.
        unsafe { self.cpu().add(offset as usize / 4).read_volatile() }
    }

    /// Writes the word at byte `offset`.
    pub fn write(&self, offset: u32, value: u32) {
        assert!(offset + 4 <= self.size, "write past a buffer");
        // SAFETY: inside the buffer, in DRAM's uncached view, which only the GPU shares.
        unsafe { self.cpu().add(offset as usize / 4).write_volatile(value) }
    }

    /// ORs `bits` into the word at byte `offset`.
    pub fn set(&self, offset: u32, bits: u32) {
        self.write(offset, self.read(offset) | bits);
    }

    /// Copies `bytes` to the start (whole words; the blobs are).
    fn fill_from(&self, bytes: &[u8]) {
        for (i, word) in bytes.chunks(4).enumerate() {
            let mut w = [0; 4];
            w[..word.len()].copy_from_slice(word);
            self.write(i as u32 * 4, u32::from_le_bytes(w));
        }
    }

    /// `PatchLIMM`: puts `value` into the USSE load-immediate instruction at byte `offset`
    /// (bits 20:0 in its first word, 25:21 at bits 8:4 and 31:26 at bits 17:12 of its second).
    fn patch_limm(&self, offset: u32, value: u32) {
        self.write(offset, (self.read(offset) & 0xFFE0_0000) | (value & 0x1F_FFFF));
        let second = self.read(offset + 4) & 0xFFFC_0E0F;
        self.write(offset + 4, second | ((value >> 17) & 0x1F0) | ((value >> 26) << 12));
    }
}

/// Physical pages for GPU memory: a region of DRAM handed out a page at a time.
struct Region {
    next: u32,
    end: u32,
}

impl Region {
    fn take(&mut self, pages: u32) -> Result<u32, Error> {
        let pa = self.next;
        let end = pa.checked_add(pages * PAGE_SIZE as u32).ok_or(Error::OutOfMemory)?;
        if end > self.end {
            return Err(Error::OutOfMemory);
        }
        self.next = end;
        Ok(pa)
    }
}

/// A heap's next free device virtual address.
struct HeapCursor {
    next: u32,
    end: u32,
}

struct Allocator<'m, 'a> {
    mmu: &'m mut Mmu<'a>,
    region: Region,
    code: HeapCursor,
    data: HeapCursor,
}

impl Allocator<'_, '_> {
    /// `size` bytes (rounded up to pages), at a multiple of `align` in the code heap or the
    /// data heap, mapped with `flags`, zeroed.
    fn alloc(&mut self, code: bool, size: u32, align: u32, flags: u32) -> Result<Buffer, Error> {
        let pages = size.div_ceil(PAGE_SIZE as u32);
        let heap = if code { &mut self.code } else { &mut self.data };
        let align = align.max(PAGE_SIZE as u32);
        let va = heap.next.next_multiple_of(align);
        let va_end = va + pages * PAGE_SIZE as u32;
        if va_end > heap.end {
            return Err(Error::HeapFull);
        }
        heap.next = va_end;
        let pa = self.region.take(pages)?;
        for page in 0..pages {
            let offset = page * PAGE_SIZE as u32;
            self.mmu.map(va + offset, pa + offset, flags)?;
        }
        let buffer = Buffer { va, pa, size: pages * PAGE_SIZE as u32 };
        for offset in (0..buffer.size).step_by(4) {
            buffer.write(offset, 0);
        }
        Ok(Buffer { size, ..buffer })
    }

    fn code(&mut self, blob: &[u8], align: u32) -> Result<Buffer, Error> {
        let buffer = self.alloc(true, blob.len() as u32, align, PTE_READ_ONLY)?;
        buffer.fill_from(blob);
        Ok(buffer)
    }
}

/// Page flags of `PVRSRV_MEM_READ | WRITE | CACHE_CONSISTENT | NO_SYNCOBJ | EDM_PROTECT`
/// (0x4f), the microkernel's own buffers.
const KERNEL_BUFFER: u32 = PTE_CACHE_CONSISTENT | PTE_EDM_PROTECT;
/// Without `EDM_PROTECT` (0x0f).
const SHARED_BUFFER: u32 = PTE_CACHE_CONSISTENT;

/// `SetUSEExecutionAddress`: a PDS `DOUTU` word for USSE code at `address` in the kernel code
/// heap: the code base register in bits 3:0, the offset from it in 8-byte units from bit 4,
/// ORed into `word`.
fn use_exec(word: u32, address: u32) -> u32 {
    let offset = address.wrapping_sub(sgx_mmu::KERNEL_CODE_HEAP);
    word | (((offset >> 23) + CODE_HEAP_INDEX) & 0xF) | ((offset << 1) & 0x00FF_FFF0)
}

/// The microkernel in GPU memory, ready for [`start`].
pub struct Microkernel {
    /// The master microkernel (`pbuKernelProgram`).
    pub kernel: Buffer,
    /// The slaves' (`pbSlaveuKernelProgram`).
    pub slave: Buffer,
    /// `SGXMKIF_HOST_CTL`.
    pub host_ctl: Buffer,
    /// `SGXMK_TA3D_CTL`.
    pub ta3d_ctl: Buffer,
    /// The kernel CCB, 0x2000 bytes, and its control (read and write offsets).
    pub ccb: Buffer,
    /// See [`Microkernel::ccb`].
    pub ccb_ctl: Buffer,
    /// The CCB event kicker (`EUR_CR_EVENT_KICKER`).
    pub kicker: Buffer,
    /// `PVRSRV_SGX_MISCINFO_INFO`, 0x5c bytes, which `GETMISCINFO` fills.
    pub misc: Buffer,
    /// Cache invalidations owed to the microkernel, sent with the next command
    /// (`ui32CacheControl`).
    cache_control: core::cell::Cell<u32>,
    init_prim1: Buffer,
    slave_events: Buffer,
    /// Physical memory used, bytes.
    pub used: u32,
}

/// `PVRSRV_USSE_EDM_INIT_COMPLETE`.
pub const INIT_COMPLETE: u32 = 1;
/// `PVRSRV_USSE_EDM_INTERRUPT_HWR`: the microkernel asks for hardware recovery.
pub const INTERRUPT_HWR: u32 = 1 << 0;
/// `PVRSRV_USSE_EDM_INTERRUPT_ACTIVE_POWER`: it asks to be powered down.
pub const INTERRUPT_ACTIVE_POWER: u32 = 1 << 1;
/// `PVRSRV_USSE_EDM_INTERRUPT_IDLE`: the GPU is idle.
pub const INTERRUPT_IDLE: u32 = 1 << 2;

/// `SGXMKIF_CMD_TYPE`: the kernel CCB's commands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Command {
    /// `SGXMKIF_CMD_TA`.
    Ta = 0,
    /// `SGXMKIF_CMD_TRANSFER`.
    Transfer = 1,
    /// `SGXMKIF_CMD_2D`.
    TwoD = 2,
    /// `SGXMKIF_CMD_POWER`.
    Power = 3,
    /// `SGXMKIF_CMD_CONTEXTSUSPEND`.
    ContextSuspend = 4,
    /// `SGXMKIF_CMD_CLEANUP`.
    Cleanup = 5,
    /// `SGXMKIF_CMD_GETMISCINFO`.
    GetMiscInfo = 6,
    /// `SGXMKIF_CMD_PROCESS_QUEUES`.
    ProcessQueues = 7,
    /// `SGXMKIF_CMD_SETHWPERFSTATUS`.
    SetHwPerfStatus = 9,
}

/// `aui32HostKickAddr`: where in the microkernel each command's handler is, as `SGXInit`
/// sets them (`ui32ServiceAddress` of a CCB command); 8 and 10 are not set in this build.
const HOST_KICK_ADDR: [u32; 11] = [0x154, 0x13A, 0x11F, 0xEE, 0xFD, 0x171, 0x2E1, 0x2A6, 0, 0x2A7, 0];

/// `ui32CacheControl` from `SGXInit`: `SGXMKIF_CC_INVAL_BIF_PT | INVAL_BIF_SL`, owed with the
/// first command.
const INITIAL_CACHE_CONTROL: u32 = 0x6;

/// Commands in the kernel CCB (`PVRSRV_SGX_KERNEL_CCB`: 256 × `SGXMKIF_COMMAND`, 32 bytes).
const CCB_SLOTS: u32 = 256;
const COMMAND_SIZE: u32 = 32;

/// What [`Microkernel::submit`] can report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SubmitError {
    /// The CCB is full: the microkernel has not read the commands before.
    Full,
}

/// `PVRSRV_SGX_MISCINFO_FEATURES` as the microkernel reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Features {
    /// `ui32CoreRev`: the hardware's `CORE_REVISION`.
    pub core_rev: u32,
    /// `ui32CoreID`: the hardware's `CORE_ID`.
    pub core_id: u32,
    /// `ui32DDKVersion`.
    pub ddk_version: u32,
    /// `ui32DDKBuild`.
    pub ddk_build: u32,
    /// `ui32CoreIdSW`: the core the microkernel was built for.
    pub core_id_sw: u32,
    /// `ui32CoreRevSW`.
    pub core_rev_sw: u32,
    /// `ui32BuildOptions`: must match the client's (`SGX_CLIENT_INIT_INFO`, 0x2036a418).
    pub build_options: u32,
}

/// `PVRSRV_USSE_MISCINFO_READY`.
const MISCINFO_READY: u32 = 1;

impl Microkernel {
    /// Puts a command in the kernel CCB and tells the microkernel, as `SGXScheduleCCBCommand`
    /// does: the command (handler address, owed cache invalidations, `data`) in the slot at
    /// the write offset, the write offset and the event kicker advanced, a barrier,
    /// `EVENT_KICK` on core 0.
    pub fn submit(&self, command: Command, data: [u32; 6]) -> Result<(), SubmitError> {
        let write = self.ccb_ctl.read(0);
        let read = self.ccb_ctl.read(4);
        if (write + 1) % CCB_SLOTS == read {
            return Err(SubmitError::Full);
        }
        let slot = write * COMMAND_SIZE;
        self.ccb.write(slot, HOST_KICK_ADDR[command as usize]);
        self.ccb.write(slot + 4, self.cache_control.replace(0));
        for (i, word) in data.into_iter().enumerate() {
            self.ccb.write(slot + 8 + 4 * i as u32, word);
        }
        barrier();
        self.ccb_ctl.write(0, (write + 1) % CCB_SLOTS);
        self.kicker.write(0, (self.kicker.read(0) + 1) & 0xFF);
        barrier();
        sgx::write(sgx::core_reg(sgx::EVENT_KICK, 0), 1);
        Ok(())
    }

    /// The kernel CCB's write and read offsets.
    pub fn ccb_offsets(&self) -> (u32, u32) {
        (self.ccb_ctl.read(0), self.ccb_ctl.read(4))
    }

    /// `SGXGetMiscInfoUkernel`: asks the microkernel for the features it reports, and waits
    /// for them up to `timeout_us`.
    pub fn misc_info(&self, timeout_us: u64) -> Option<Features> {
        for offset in (0..0x5C).step_by(4) {
            self.misc.write(offset, 0);
        }
        self.submit(Command::GetMiscInfo, [0, self.misc.va, 0, 0, 0, 0]).ok()?;
        let mct = Mct::new();
        let begin = mct.micros();
        while self.misc.read(0) & MISCINFO_READY == 0 {
            if mct.micros() - begin > timeout_us {
                return None;
            }
        }
        let word = |i: u32| self.misc.read(4 + 4 * i);
        Some(Features {
            core_rev: word(0),
            core_id: word(1),
            ddk_version: word(2),
            ddk_build: word(3),
            core_id_sw: word(4),
            core_rev_sw: word(5),
            build_options: word(6),
        })
    }

    /// `HostCtl.ui32InitStatus`.
    pub fn init_status(&self) -> u32 {
        self.host_ctl.read(0)
    }

    /// `HostCtl.ui32InterruptFlags`: why the microkernel interrupted
    /// (`PVRSRV_USSE_EDM_INTERRUPT_*`: [`INTERRUPT_HWR`], [`INTERRUPT_ACTIVE_POWER`],
    /// [`INTERRUPT_IDLE`]).
    pub fn interrupt_flags(&self) -> u32 {
        self.host_ctl.read(0x20)
    }

    /// `HostCtl.ui32InterruptCount`: interrupts the microkernel has raised.
    pub fn interrupt_count(&self) -> u32 {
        self.host_ctl.read(0x88)
    }

    /// `HostCtl.ui32AssertFail`: the microkernel's assertion code, 0 if none.
    pub fn assert_fail(&self) -> u32 {
        self.host_ctl.read(0x38)
    }
}

/// Puts the microkernel and everything it needs into GPU memory, as `SGXInit` does: the
/// physical pages come from `region` (`region_size` bytes, page-aligned, in DRAM), the
/// mappings go into `tables`, whose directory the microkernel is told (`ui32KernelPDDevPAddr`).
/// Call [`Mmu::sync`] afterwards, before the GPU walks it.
pub fn load(tables: &mut Mmu, blobs: &Blobs, region: u32, region_size: u32) -> Result<Microkernel, Error> {
    if let Some((name, _, _)) = blobs.check().into_iter().find(|(_, _, ok)| !ok) {
        return Err(Error::Blob(name));
    }
    let end = region.checked_add(region_size).ok_or(Error::Region)?;
    if !(region as usize).is_multiple_of(PAGE_SIZE)
        || (region as usize) < soc::DRAM_BASE
        || end as usize > soc::DRAM_BASE + mmu::DRAM_UNCACHED_SIZE
        || end as usize > soc::DRAM_NS_END
    {
        return Err(Error::Region);
    }
    // Whatever the cached view of the region still holds must not be written back over
    // what is written through the uncached one.
    mmu::invalidate_dcache_range(region as usize, region_size as usize);
    let directory = tables.directory_address();
    let code_heap = sgx_mmu::HEAPS.iter().find(|h| h.base == sgx_mmu::KERNEL_CODE_HEAP).map_or(0, |h| h.size);
    let mut a = Allocator {
        mmu: tables,
        region: Region { next: region, end },
        code: HeapCursor { next: sgx_mmu::KERNEL_CODE_HEAP, end: sgx_mmu::KERNEL_CODE_HEAP + code_heap },
        data: HeapCursor { next: KERNEL_DATA_HEAP, end: KERNEL_DATA_HEAP + 0x0500_0000 - 0x1000 },
    };

    // The kernel data heap: CCB, its control, the kicker, TA/3D and host control.
    let ccb = a.alloc(false, 0x2000, 0x1000, KERNEL_BUFFER)?;
    let ccb_ctl = a.alloc(false, 8, 0x1000, KERNEL_BUFFER)?;
    let kicker = a.alloc(false, 4, 0x10, KERNEL_BUFFER)?;
    let ta3d = a.alloc(false, 0x1A4, 0x20, KERNEL_BUFFER)?;
    let host = a.alloc(false, 0x8C, 0x20, KERNEL_BUFFER)?;
    ta3d.write(0x00, ta3d.va); // sMKSecAttr.sTA3DCtl
    ta3d.write(0x04, host.va); // sMKSecAttr.sHostCtl
    ta3d.write(0x08, ccb_ctl.va); // sMKSecAttr.sCCBCtl
    let ptla = a.alloc(false, 4, 0x20, SHARED_BUFFER)?;
    ta3d.write(0xC8, ptla.va); // sPTLAWriteBackDevVAddr
    ta3d.write(0x0C + 0x08, 2); // sMKState.ui32BlockedPriority
    ta3d.write(0xB8, ccb.va); // sKernelCCB
    ta3d.write(0xBC, directory); // ui32KernelPDDevPAddr
    let misc = a.alloc(false, 0x5C, 0x20, KERNEL_BUFFER)?;
    let hwperf = a.alloc(false, 0x1040C, 0x20, KERNEL_BUFFER)?;
    ta3d.write(0x158, hwperf.va); // sHWPerfCBDevVAddr
    ta3d.write(0x0C + 0x94, 0); // sMKState.ui32HWPerfFlags (app hint HWPerfFlags, 0)
    let ta_sig = a.alloc(false, 0x418, 0x20, KERNEL_BUFFER)?;
    let sig3d = a.alloc(false, 0x724, 0x20, KERNEL_BUFFER)?;
    ta_sig.write(0, 4);
    for (i, reg) in [0x900, 0x904, 0x908, 0x90C].into_iter().enumerate() {
        ta_sig.write(8 + 4 * i as u32, reg);
    }
    sig3d.write(0, 7);
    for (i, reg) in [0x910, 0x914, 0x918, 0x91C, 0x920, 0x924, 0x30C].into_iter().enumerate() {
        sig3d.write(8 + 4 * i as u32, reg);
    }
    ta3d.write(0x15C, ta_sig.va);
    ta3d.write(0x160, sig3d.va);

    // The master microkernel.
    let k = a.code(blobs.kernel, 8)?;
    k.set(0x28A0, 0x223E);

    // The slaves' microkernel and their events PDS program.
    let s = a.code(blobs.slave, 8)?;
    s.set(0x70, ((s.va + 0x40 - sgx_mmu::KERNEL_CODE_HEAP) & 0x7F_FFFF) >> 3);
    let slave_task = [use_exec(0x0800_0000, s.va), 1, 0];
    let se = a.code(blobs.slave_events, 0x10)?;
    se.write(0x20, slave_task[0]);
    se.write(0x24, slave_task[1]);
    se.write(0x08, slave_task[2]);
    se.write(0x00, 0);
    se.write(0x04, 0x100);
    se.write(0x10, ta3d.va);
    se.write(0x14, 0x200);

    // The PDS programs that start the microkernel.
    let p1 = a.code(blobs.init_prim1, 0x10)?;
    p1.write(0x08, 0);
    p1.write(0x00, use_exec(0, k.va + 0x18F0) | 0x0800_0000);
    p1.write(0x04, 1);
    let sec = a.code(blobs.init_sec, 0x10)?;
    sec.write(0x14, 1);
    sec.write(0x00, ta3d.va);
    sec.write(0x10, use_exec(0, k.va + 0x1980));
    sec.write(0x04, 0x3F);
    sec.write(0x08, 0);
    let p2 = a.code(blobs.init_prim2, 0x10)?;
    p2.write(0x08, 0);
    p2.write(0x00, use_exec(0, k.va + 0x1990) | 0x0800_0000);
    p2.write(0x04, 1);

    // VDM context store.
    let vu = a.code(blobs.vdm_store_use, 8)?;
    vu.patch_limm(0x10, ta3d.va + 0xDC);
    let vp = a.code(blobs.vdm_store_pds, 0x10)?;
    vp.write(0x04, 0);
    vp.write(0x08, 0);
    vp.write(0x00, use_exec(0x0100_0000, vu.va));
    k.patch_limm(0x10F98, (vp.va >> 4) | 0x2000_0000);
    k.patch_limm(0x10FA0, 0x0A02_8201);

    // TA state restore.
    let tu = a.code(blobs.ta_restore_use, 8)?;
    let tp = a.code(blobs.ta_restore_pds, 0x10)?;
    tp.write(0x00, ta3d.va);
    tp.write(0x04, 0);
    tp.write(0x10, use_exec(0, tu.va));
    tp.write(0x14, 1);
    tp.write(0x08, 0);
    k.patch_limm(0xEAA0, tp.va >> 4);
    k.patch_limm(0xEAA8, 0x1202_2207);

    // Secondary attribute restore; its PDS program is written by the microkernel (0x4b).
    let au = a.code(blobs.sa_restore_use, 8)?;
    let ap = a.alloc(true, blobs.sa_restore_pds.len() as u32, 0x10, KERNEL_BUFFER & !PTE_CACHE_CONSISTENT)?;
    ap.fill_from(blobs.sa_restore_pds);
    ap.write(0x00, use_exec(0x0500_0000, au.va));
    ap.write(0x04, 3);
    ap.write(0x08, 0);
    ta3d.write(0x148, ap.va + 0x10);
    ta3d.write(0x14C, ap.va + 0x14);
    ta3d.write(0x150, ap.va + 0x34);
    ta3d.write(0x154, ap.va + 0x30);
    k.patch_limm(0xECA0, ap.va >> 4);
    k.patch_limm(0xEC78, 0x2200_E105);

    // The events PDS program: the generic, TA, SPM, 3D and 2D handlers.
    let e = a.code(blobs.events, 0x10)?;
    e.write(0x00, 0);
    e.write(0x04, 0x100);
    e.write(0x10, 0x200);
    e.write(0x20, 1);
    e.write(0x24, 0);
    e.write(0x28, use_exec(0, k.va + 0x30) | 0x0800_0000);
    e.write(0x18, use_exec(0, k.va + 0x3BE0) | 0x0800_0000);
    e.write(0x1C, use_exec(0, k.va + 0x6FA0) | 0x0800_0000);
    e.write(0x0C, use_exec(0, k.va + 0x8FA0) | 0x0800_0000);
    e.write(0x08, use_exec(0, k.va + 0xD4B0) | 0x0800_0000);

    // The loopback PDS program.
    let l = a.code(blobs.loopback, 0x10)?;
    l.write(0x00, 0);
    l.write(0x04, 0x200);
    l.write(0x18, 0x0012_0080);
    l.write(0x0C, 0x0004_000F);
    l.write(0x10, use_exec(0, k.va + 0x92F0) | 0x0800_0000);
    l.write(0x20, use_exec(0, k.va + 0x3DB0) | 0x0800_0000);
    l.write(0x40, use_exec(0, k.va + 0x7070) | 0x0800_0000);
    for offset in [0x14, 0x24, 0x34, 0x44] {
        l.write(offset, 1);
    }
    l.write(0x08, 0);
    l.write(0x30, use_exec(0, k.va + 0xD800) | 0x0800_0000);
    l.write(0x1C, 0x0021_0000);
    k.patch_limm(0xFFF8, 0x0280_0900);
    k.patch_limm(0x10010, l.va >> 4);

    // The microkernel's init: where the other init programs and TA/3D control are.
    k.patch_limm(0x18F0, 0x0100_1000);
    k.patch_limm(0x1900, sec.va >> 4);
    k.patch_limm(0x1908, ta3d.va);
    k.patch_limm(0x1940, 0x0080_0900);
    k.patch_limm(0x1950, p2.va >> 4);
    k.patch_limm(0x19B0, e.va & !0xF);
    k.patch_limm(0x19C0, 6);

    // The clear-clip workaround: its VDM stream, indices, PDS and USE programs, and the PSG
    // region base (its parameter memory, DPM page tables and TPC are referenced nowhere in
    // the init and are left out).
    let cv = a.alloc(false, 0x80, 0x80, KERNEL_BUFFER)?;
    cv.fill_from(blobs.clip_vdm);
    let ci = a.alloc(false, 0x60, 0x80, KERNEL_BUFFER)?;
    for i in 0..0x18 {
        ci.write(4 * i, i);
    }
    let cp = a.alloc(false, 0x200, 0x80, KERNEL_BUFFER)?;
    cp.fill_from(blobs.clip_pds);
    let cu = a.alloc(false, 0x200, 0x80, KERNEL_BUFFER)?;
    cu.fill_from(blobs.clip_use);
    let psg = a.alloc(false, 0xC000, 0x1000, SHARED_BUFFER)?;
    cv.set(0x00, cp.va >> 4);
    cv.set(0x14, (cp.va + 0x50) >> 4);
    cv.set(0x1C, (cp.va + 0xA0) >> 4);
    cv.set(0x0C, ci.va);
    for (offset, use_offset) in [(0x20, 0), (0x70, 0x80), (0xC0, 0x118)] {
        cp.write(offset, ((((cu.va + use_offset) & 0x7F_FFFF) >> 3) << 4) | 0x0100_000E);
    }
    k.patch_limm(0x1AF8, cu.va & 0xFF80_0000);
    k.patch_limm(0x1C20, psg.va);

    // Host control, as `SGXUpdateTimingInfo` sets it: lockup detection every 10 timer ticks
    // (1000 Hz / 100 Hz), the timer at 1 kHz of the core clock, no active power management.
    host.write(0x04, 0); // ui32PowerStatus
    host.write(0x14, 10); // ui32HWRecoverySampleRate
    host.write(0x18, CLOCK_HZ / 1000); // ui32uKernelTimerClock
    host.write(0x1C, 0); // ui32ActivePowManSampleRate

    let used = a.region.next - region;
    Ok(Microkernel {
        kernel: k,
        slave: s,
        host_ctl: host,
        ta3d_ctl: ta3d,
        ccb,
        ccb_ctl,
        kicker,
        misc,
        init_prim1: p1,
        slave_events: se,
        cache_control: core::cell::Cell::new(INITIAL_CACHE_CONTROL),
        used,
    })
}

/// Init script part 2 in full, as `SGXInit` builds it, then the start (`SGXInitialise`): the
/// host clock in host control, `ui32InitStatus` 0, a barrier, `EVENT_KICK2` on core 0. The
/// GPU must be reset ([`sgx::init_part1`], [`sgx::reset`]) with the directory set
/// ([`sgx::set_directory`]).
///
/// # Panics
///
/// With the power domain off.
pub fn start(uk: &Microkernel) {
    let code = sgx_mmu::KERNEL_CODE_HEAP;
    sgx::init_part2_fixed();
    sgx::write(0x0130, 0x4000); // EVENT_HOST_ENABLE: the SW event
    sgx::write(0x0AC4, uk.kicker.va); // EVENT_KICKER
    sgx::write(0x0A68, uk.slave_events.va & !0xF);
    sgx::write(0x0A6C, 3);
    sgx::write(0x0A70, 0x12001);
    sgx::write(0x8A68, uk.init_prim1.va & !0xF);
    sgx::write(0x8A6C, 1);
    sgx::write(0x8A70, 0x12001);
    sgx::write(0x8A58, 0x2200_C000);
    sgx::write(0x4A58, 0x0804_300F);
    sgx::write(0x4808, 4); // app hint MPPimShareReservePages
    sgx::write(0x4144, 1000); // MPSplitThreshold, MPCoreAllocationMode 0
    sgx::write(0x414C, 0);
    let slave_start = (uk.slave.va + 0x70 - code) >> 3;
    sgx::write(0xCBA0, slave_start);
    sgx::write(0x10BA0, slave_start);
    sgx::write(0x8BA0, (uk.kernel.va + 0x2880 - code) >> 3);
    sgx::write(0x0BB4, 0);

    uk.kicker.write(0, 0);
    uk.host_ctl.write(0x34, Mct::new().micros() as u32); // ui32HostClock
    uk.host_ctl.write(0x00, 0); // ui32InitStatus
    barrier();
    sgx::write(sgx::core_reg(sgx::EVENT_KICK2, 0), 1);
}

/// Orders the CPU's writes to GPU memory before what follows (`OSWriteMemoryBarrier`).
fn barrier() {
    // SAFETY: a barrier only orders memory accesses.
    unsafe { asm!("dsb sy", options(nostack, preserves_flags)) };
}
