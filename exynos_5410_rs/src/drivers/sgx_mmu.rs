//! The PowerVR SGX544MP3's MMU: page tables in DRAM that the GPU walks, and the vendor
//! driver's layout of the GPU's virtual address space.
//!
//! From the vendor kernel, `drivers/gpu/pvr/services4/srvkm/`: the entry format is
//! `hwdefs/sgxmmu.h`, the walk `devices/sgx/mmu.c`, the heaps `devices/sgx/sgxconfig.h` with
//! this build's defines (32-bit address space, no `FIX_HW_BRN_31620`, no 36-bit MMU, no
//! general mapping heap, no memory tiling, `SUPPORT_PERCONTEXT_PB`).
//!
//! - Two levels, 4 KiB pages: a page directory of 1024 entries, each for 4 MiB, pointing at a
//!   page table of 1024 entries, each for 4 KiB. The directory's physical address goes in a
//!   BIF directory list register ([`sgx::set_directory`](super::sgx::set_directory)).
//! - Device physical addresses are CPU physical addresses (`sysconfig.c`
//!   `SysCpuPAddrToDevPAddr` is the identity), and this crate's MMU maps DRAM to itself, so a
//!   page's address in the program is the address the GPU is given.
//! - The GPU does not snoop the CPU's caches: the tables are cleaned out to DRAM
//!   ([`Mmu::sync`]) before the GPU is told about them, and the BIF's caches invalidated.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

use crate::{mmu, soc};

/// `SGX_MMU_PAGE_SIZE`.
pub const PAGE_SIZE: usize = 4096;
/// Entries in a directory or a table (`SGX_MMU_PD_SIZE`, `SGX_MMU_PT_SIZE`).
pub const ENTRIES: usize = 1024;
/// What one directory entry covers: 4 MiB.
pub const TABLE_SPAN: u32 = (ENTRIES * PAGE_SIZE) as u32;

/// `SGX_MMU_PDE_VALID`. Bits 3:1 are the page size of the table (`SGX_MMU_PDE_PAGE_SIZE_*`),
/// 0 for 4 KiB, the only size used here; bits 31:12 the table's address.
pub const PDE_VALID: u32 = 1 << 0;
/// `SGX_MMU_PTE_VALID`; bits 31:12 are the page's address.
pub const PTE_VALID: u32 = 1 << 0;
/// `SGX_MMU_PTE_WRITEONLY`: a buffer the GPU only writes.
pub const PTE_WRITE_ONLY: u32 = 1 << 1;
/// `SGX_MMU_PTE_READONLY`: a buffer the GPU only reads (code, for one).
pub const PTE_READ_ONLY: u32 = 1 << 2;
/// `SGX_MMU_PTE_CACHECONSISTENT`, set by the driver for `PVRSRV_MEM_CACHE_CONSISTENT`.
pub const PTE_CACHE_CONSISTENT: u32 = 1 << 3;
/// `SGX_MMU_PTE_EDMPROTECT`, for `PVRSRV_MEM_EDM_PROTECT`: only the microkernel may write.
pub const PTE_EDM_PROTECT: u32 = 1 << 4;

/// A region of the GPU's virtual address space, as the vendor driver lays it out
/// (`SGXBuildDeviceMemoryInfo`'s heaps in `sgxinit.c`). The microkernel and the init scripts
/// in `libsrv_init.so` take these addresses for granted (the `USE_CODE_BASE` registers, the
/// PDS programs in the kernel code heap).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Heap {
    /// The driver's name for it.
    pub name: &'static str,
    /// First address.
    pub base: u32,
    /// Size in bytes; each heap leaves its last page unused.
    pub size: u32,
}

/// The heaps of this build, in address order. The shared parameter buffer heap is empty with
/// `SUPPORT_PERCONTEXT_PB`; the pixel and vertex shader heaps are 10 and 4 code segments of
/// 8 MiB (`SGX_USE_CODE_SEGMENT_RANGE_BITS` 23), less a page.
pub const HEAPS: [Heap; 11] = [
    Heap { name: "General", base: GENERAL_HEAP, size: 0xC200_0000 - 0x1000 },
    Heap { name: "Percontext 3DParameters", base: PARAMETERS_HEAP, size: 0x1000_0000 - 0x1000 },
    Heap { name: "TA Data", base: TA_DATA_HEAP, size: 0x0D00_0000 - 0x1000 },
    Heap { name: "CacheCoherent", base: SYNC_HEAP, size: 0x0100_0000 - 0x1000 },
    Heap { name: "PDSPixelCodeData", base: PDS_PIXEL_HEAP, size: 0x0200_0000 - 0x1000 },
    Heap { name: "Kernel Code", base: KERNEL_CODE_HEAP, size: 0x0008_0000 - 0x1000 },
    Heap { name: "PDSVertexCodeData", base: PDS_VERTEX_HEAP, size: 0x01C0_0000 - 0x1000 },
    Heap { name: "KernelData", base: KERNEL_DATA_HEAP, size: 0x0500_0000 - 0x1000 },
    Heap { name: "PixelShaderUSSE", base: PIXEL_USSE_HEAP, size: (10 << 23) - 0x1000 },
    Heap { name: "VertexShaderUSSE", base: VERTEX_USSE_HEAP, size: (4 << 23) - 0x1000 },
    Heap { name: "2D (unused with PTLA)", base: 0x0010_0000, size: 0x0800_0000 - 0x0010_0000 - 0x1000 },
];

/// `SGX_KERNEL_CODE_HEAP_BASE`: the microkernel and its PDS programs.
pub const KERNEL_CODE_HEAP: u32 = 0xF200_0000;
/// `SGX_GENERAL_HEAP_BASE`: render surfaces, the render context's buffers.
pub const GENERAL_HEAP: u32 = 0x1000_0000;
/// `SGX_PERCONTEXT_3DPARAMETERS_HEAP_BASE`: the parameter buffer (heap ID 10).
pub const PARAMETERS_HEAP: u32 = 0xD200_0000;
/// `SGX_TADATA_HEAP_BASE`: region headers, tail pointers, the TA's context (heap ID 1).
pub const TA_DATA_HEAP: u32 = 0xE200_0000;
/// `SGX_SYNCINFO_HEAP_BASE` ("CacheCoherent"): sync objects and locks (heap ID 8).
pub const SYNC_HEAP: u32 = 0xEF00_0000;
/// `SGX_PDSPIXEL_CODEDATA_HEAP_BASE`: pixel PDS programs.
pub const PDS_PIXEL_HEAP: u32 = 0xF000_0000;
/// `SGX_PDSVERTEX_CODEDATA_HEAP_BASE`: vertex (and VDM state) PDS programs.
pub const PDS_VERTEX_HEAP: u32 = 0xF240_0000;
/// `SGX_KERNEL_DATA_HEAP_BASE`: the microkernel's structures (heap ID 3).
pub const KERNEL_DATA_HEAP: u32 = 0xF400_0000;
/// `SGX_PIXELSHADER_HEAP_BASE`: pixel USSE code, `USE_CODE_BASE_0..9`.
pub const PIXEL_USSE_HEAP: u32 = 0xF900_0000;
/// `SGX_VERTEXSHADER_HEAP_BASE`: vertex USSE code, `USE_CODE_BASE_10..13`.
pub const VERTEX_USSE_HEAP: u32 = 0xFE00_0000;

/// A page of GPU-visible memory: a directory, a table, or data.
#[repr(C, align(4096))]
pub struct Page(pub [u32; ENTRIES]);

impl Page {
    /// Its physical address, which is the device physical address.
    pub fn address(&self) -> u32 {
        self as *const Page as u32
    }
}

/// Pages in this crate's image for the GPU: 128 KiB, taken once with [`take_pages`].
pub const POOL_PAGES: usize = 32;

struct Pool(UnsafeCell<[Page; POOL_PAGES]>);

// SAFETY: handed out once, by `take_pages`.
unsafe impl Sync for Pool {}

static POOL: Pool = Pool(UnsafeCell::new([const { Page([0; ENTRIES]) }; POOL_PAGES]));
static POOL_TAKEN: AtomicBool = AtomicBool::new(false);

/// The pool of [`POOL_PAGES`] pages, the first time; `None` after.
pub fn take_pages() -> Option<&'static mut [Page; POOL_PAGES]> {
    if POOL_TAKEN.swap(true, Ordering::AcqRel) {
        return None;
    }
    // SAFETY: the flag lets this through once, so this is the only reference.
    Some(unsafe { &mut *POOL.0.get() })
}

/// What [`Mmu::map`] can refuse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapError {
    /// An address not on a page boundary.
    Unaligned,
    /// No page left for another page table.
    NoTable,
    /// The page is mapped already.
    Mapped(u32),
}

/// A page directory with its tables, built from pages the caller gives.
pub struct Mmu<'a> {
    directory: &'a mut Page,
    tables: &'a mut [Page],
    used: usize,
}

impl<'a> Mmu<'a> {
    /// An empty directory in `directory`; `tables` are taken as page tables when needed.
    ///
    /// # Panics
    ///
    /// If a page is not in DRAM, where the GPU can reach it.
    pub fn new(directory: &'a mut Page, tables: &'a mut [Page]) -> Self {
        let in_dram = |page: &Page| (soc::DRAM_BASE..soc::DRAM_NS_END).contains(&(page.address() as usize));
        assert!(in_dram(directory) && tables.iter().all(in_dram), "GPU page tables outside DRAM");
        directory.0.fill(0);
        Mmu { directory, tables, used: 0 }
    }

    /// The directory's address, for a BIF directory list register.
    pub fn directory_address(&self) -> u32 {
        self.directory.address()
    }

    /// Maps the 4 KiB page at device virtual `va` to physical `pa` with the `PTE_*` flags in
    /// `flags` ([`PTE_VALID`] is added).
    pub fn map(&mut self, va: u32, pa: u32, flags: u32) -> Result<(), MapError> {
        if !va.is_multiple_of(PAGE_SIZE as u32) || !pa.is_multiple_of(PAGE_SIZE as u32) {
            return Err(MapError::Unaligned);
        }
        let pde = &mut self.directory.0[(va >> 22) as usize];
        let table = if *pde & PDE_VALID == 0 {
            let table = self.tables.get_mut(self.used).ok_or(MapError::NoTable)?;
            self.used += 1;
            table.0.fill(0);
            *pde = table.address() | PDE_VALID;
            table
        } else {
            let index = Self::index(&self.tables[..self.used], *pde).ok_or(MapError::NoTable)?;
            &mut self.tables[index]
        };
        let pte = &mut table.0[((va >> 12) & 0x3FF) as usize];
        if *pte & PTE_VALID != 0 {
            return Err(MapError::Mapped(*pte));
        }
        *pte = pa | flags | PTE_VALID;
        Ok(())
    }

    /// Unmaps the page at device virtual `va`: its entry, or `None` if it was not mapped. The
    /// page table stays (in the directory, for the next [`map`](Self::map) there). The GPU
    /// sees it only after [`sync`](Self::sync) and the BIF's page table cache invalidated
    /// (`SGXMKIF_CC_INVAL_BIF_PT`, as `MMU_InvalidatePageTableCache` owes it).
    pub fn unmap(&mut self, va: u32) -> Option<u32> {
        let pde = self.directory.0[(va >> 22) as usize];
        if pde & PDE_VALID == 0 {
            return None;
        }
        let index = Self::index(&self.tables[..self.used], pde)?;
        let pte = &mut self.tables[index].0[((va >> 12) & 0x3FF) as usize];
        let old = *pte;
        *pte = 0;
        (old & PTE_VALID != 0).then_some(old)
    }

    /// What `va` translates to, the way the GPU walks: the entry, or `None`.
    pub fn lookup(&self, va: u32) -> Option<u32> {
        let pde = self.directory.0[(va >> 22) as usize];
        if pde & PDE_VALID == 0 {
            return None;
        }
        let index = Self::index(&self.tables[..self.used], pde)?;
        let pte = self.tables[index].0[((va >> 12) & 0x3FF) as usize];
        (pte & PTE_VALID != 0).then_some(pte)
    }

    /// Which of `tables` (pages one after the other: a slice) a directory entry points at:
    /// found by its place, not by a search (a map of all of DRAM takes some 500 tables).
    fn index(tables: &[Page], pde: u32) -> Option<usize> {
        let address = pde & !(PAGE_SIZE as u32 - 1);
        let first = tables.first()?.address();
        let index = (address.checked_sub(first)? as usize) / PAGE_SIZE;
        (tables.get(index)?.address() == address).then_some(index)
    }

    /// Page tables in use.
    pub fn tables_used(&self) -> usize {
        self.used
    }

    /// Writes the directory and the tables in use out to DRAM, for the GPU to read.
    pub fn sync(&self) {
        mmu::clean_dcache_range(self.directory.address() as usize, PAGE_SIZE);
        for table in &self.tables[..self.used] {
            mmu::clean_dcache_range(table.address() as usize, PAGE_SIZE);
        }
    }
}
