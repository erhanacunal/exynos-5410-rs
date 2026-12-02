//! GPU memory for the SGX544MP3: physical pages from one region of DRAM, mapped at addresses
//! in the vendor driver's heaps ([`sgx_mmu::HEAPS`]) of one page directory, the way
//! `PVRSRVAllocDeviceMem` hands them out.
//!
//! Every buffer takes whole pages of its own, physically contiguous, so that each page's flags
//! are its buffer's; each heap is filled upwards from its base. The CPU reaches the buffers
//! through the uncached view of DRAM ([`mmu::DRAM_UNCACHED`](crate::mmu::DRAM_UNCACHED)) with
//! the MMU on, and at their physical addresses with it off, so nothing the GPU reads or writes
//! sits in the CPU's caches.

use super::sgx_mmu::{self, HEAPS, MapError, Mmu, PAGE_SIZE};
use crate::{mmu, soc};

/// What allocating can refuse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The physical region is used up.
    OutOfMemory,
    /// A heap's address range is used up.
    HeapFull,
    /// No heap starts at that address.
    NoHeap(u32),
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

/// `PVRSRV_MEM_READ | WRITE | NO_SYNCOBJ` (0x0b): plain pages.
pub const PLAIN: u32 = 0;
/// `PVRSRV_MEM_CACHE_CONSISTENT` added (0x0f).
pub const CONSISTENT: u32 = sgx_mmu::PTE_CACHE_CONSISTENT;
/// `PVRSRV_MEM_EDM_PROTECT` added (0x4b): only the microkernel writes.
pub const PROTECTED: u32 = sgx_mmu::PTE_EDM_PROTECT;
/// Both (0x4f), the microkernel's own structures.
pub const KERNEL: u32 = sgx_mmu::PTE_CACHE_CONSISTENT | sgx_mmu::PTE_EDM_PROTECT;
/// No `PVRSRV_MEM_WRITE`: code.
pub const READ_ONLY: u32 = sgx_mmu::PTE_READ_ONLY;

/// A buffer in GPU memory: its device virtual address, and the CPU's view of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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
        let address = if mmu::is_enabled() { mmu::uncached(pa).expect("checked by Memory") } else { pa };
        address as *mut u32
    }

    /// Where the CPU writes its words (DRAM's uncached view): `size / 4` of them, for writing
    /// many at once.
    pub fn words_ptr(&self) -> *mut u32 {
        self.cpu()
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

    /// Writes `words` from byte `offset` on.
    pub fn write_words(&self, offset: u32, words: &[u32]) {
        for (i, &word) in words.iter().enumerate() {
            self.write(offset + 4 * i as u32, word);
        }
    }

    /// ORs `bits` into the word at byte `offset`.
    pub fn set(&self, offset: u32, bits: u32) {
        self.write(offset, self.read(offset) | bits);
    }

    /// Copies `bytes` to the start (whole words; the blobs are).
    pub fn fill_from(&self, bytes: &[u8]) {
        for (i, word) in bytes.chunks(4).enumerate() {
            let mut w = [0; 4];
            w[..word.len()].copy_from_slice(word);
            self.write(i as u32 * 4, u32::from_le_bytes(w));
        }
    }

    /// Writes `value` to every word.
    pub fn fill(&self, value: u32) {
        for offset in (0..self.size & !3).step_by(4) {
            self.write(offset, value);
        }
    }
}

/// What hands out GPU memory: [`Memory`] a page or more for each buffer, [`Packed`] small
/// buffers several to a page.
pub trait Allocator {
    /// `size` bytes of the heap that starts at `heap`, at a multiple of `align`, mapped with
    /// the `PTE_*` flags in `flags`, zeroed.
    fn alloc(&mut self, heap: u32, size: u32, align: u32, flags: u32) -> Result<Buffer, Error>;

    /// [`alloc`](Self::alloc), filled with `words`.
    fn alloc_words(&mut self, heap: u32, words: &[u32], align: u32, flags: u32) -> Result<Buffer, Error> {
        let buffer = self.alloc(heap, 4 * words.len() as u32, align, flags)?;
        buffer.write_words(0, words);
        Ok(buffer)
    }

    /// [`alloc`](Self::alloc), filled with `blob`.
    fn alloc_blob(&mut self, heap: u32, blob: &[u8], align: u32, flags: u32) -> Result<Buffer, Error> {
        let buffer = self.alloc(heap, blob.len() as u32, align, flags)?;
        buffer.fill_from(blob);
        Ok(buffer)
    }
}

impl Allocator for Memory<'_> {
    fn alloc(&mut self, heap: u32, size: u32, align: u32, flags: u32) -> Result<Buffer, Error> {
        Memory::alloc(self, heap, size, align, flags)
    }
}

/// The page a [`Packed`] fills in one heap: the page, its flags, the bytes used.
#[derive(Clone, Copy)]
struct Open {
    page: Buffer,
    flags: u32,
    used: u32,
}

/// Buffers of up to [`PACKED_MAX`] bytes packed into shared pages of a [`Memory`], one page
/// open in each heap, filled upwards; larger ones (or of other flags than the open page's)
/// a page or more of their own, as [`Memory::alloc`] gives them. The pages stay the
/// `Memory`'s (handed back by [`Memory::release`] as any): for many small buffers made
/// together, the programs and state of a frame, where a page each cost a page of zeroing each.
pub struct Packed<'m, 'a> {
    memory: &'m mut Memory<'a>,
    open: [Option<Open>; HEAPS.len()],
}

/// The largest buffer [`Packed`] puts in a shared page.
pub const PACKED_MAX: u32 = 1024;

impl<'m, 'a> Packed<'m, 'a> {
    /// Packs into new pages of `memory`.
    pub fn new(memory: &'m mut Memory<'a>) -> Self {
        Packed { memory, open: [None; HEAPS.len()] }
    }

    /// The memory the pages come from.
    pub fn memory(&mut self) -> &mut Memory<'a> {
        self.memory
    }
}

impl Allocator for Packed<'_, '_> {
    fn alloc(&mut self, heap: u32, size: u32, align: u32, flags: u32) -> Result<Buffer, Error> {
        let size = size.max(1);
        if size > PACKED_MAX || align > PAGE_SIZE as u32 {
            return self.memory.alloc(heap, size, align, flags);
        }
        let index = self.memory.heap(heap)?;
        let align = align.max(4);
        if let Some(open) = &mut self.open[index]
            && open.flags == flags
        {
            let offset = open.used.next_multiple_of(align);
            if offset + size <= PAGE_SIZE as u32 {
                open.used = offset + size;
                // The page was zeroed when it was taken, and nothing else had these bytes.
                return Ok(Buffer { va: open.page.va + offset, pa: open.page.pa + offset, size });
            }
        }
        let page = self.memory.alloc(heap, PAGE_SIZE as u32, PAGE_SIZE as u32, flags)?;
        self.open[index] = Some(Open { page, flags, used: size });
        Ok(Buffer { size, ..page })
    }
}

/// A fixed block of pages in each of some heaps, handed out upwards and all taken back at once
/// with [`reset`](Self::reset): the memory of a frame, used again for a later one, with
/// nothing mapped or unmapped meanwhile. Every buffer from it has the arena's flags, whatever
/// `flags` asks for.
///
/// Before a reset, the frame that used it must be done with it (its render finished). The GPU
/// may hold what it read from it in its caches: what changes at an address it read before
/// needs `SGXMKIF_CC_INVAL_DATA` with the next kick; with [`CONSISTENT`] pages (as is best)
/// the system level cache holds none of it.
pub struct Arena {
    blocks: [Option<Open>; HEAPS.len()],
}

impl Arena {
    /// An arena with `size` bytes (rounded up to pages) in the heap at `heap` for each of
    /// `sizes`, mapped with `flags`.
    pub fn new(memory: &mut Memory, sizes: &[(u32, u32)], flags: u32) -> Result<Arena, Error> {
        let mut blocks = [None; HEAPS.len()];
        for &(heap, size) in sizes {
            let index = memory.heap(heap)?;
            let page = memory.alloc(heap, size, PAGE_SIZE as u32, flags)?;
            blocks[index] = Some(Open { page: Buffer { size: size.next_multiple_of(PAGE_SIZE as u32), ..page }, flags, used: 0 });
        }
        Ok(Arena { blocks })
    }

    /// As [`Allocator::alloc`] but not zeroed: for what is written whole at once (a frame's
    /// vertices).
    pub fn alloc_unzeroed(&mut self, heap: u32, size: u32, align: u32) -> Result<Buffer, Error> {
        let index = HEAPS.iter().position(|h| h.base == heap).ok_or(Error::NoHeap(heap))?;
        let block = self.blocks[index].as_mut().ok_or(Error::NoHeap(heap))?;
        let size = size.max(1);
        let offset = block.used.next_multiple_of(align.max(4));
        if offset + size > block.page.size {
            return Err(Error::HeapFull);
        }
        block.used = offset + size;
        Ok(Buffer { va: block.page.va + offset, pa: block.page.pa + offset, size })
    }

    /// Takes everything back.
    pub fn reset(&mut self) {
        for block in self.blocks.iter_mut().flatten() {
            block.used = 0;
        }
    }

    /// Bytes handed out since the last reset, in all its heaps.
    pub fn used(&self) -> u32 {
        self.blocks.iter().flatten().map(|b| b.used).sum()
    }
}

impl Allocator for Arena {
    /// From the arena's block in `heap`: [`Error::NoHeap`] if it has none, [`Error::HeapFull`]
    /// once it is used up. Zeroed.
    fn alloc(&mut self, heap: u32, size: u32, align: u32, _flags: u32) -> Result<Buffer, Error> {
        let index = HEAPS.iter().position(|h| h.base == heap).ok_or(Error::NoHeap(heap))?;
        let block = self.blocks[index].as_mut().ok_or(Error::NoHeap(heap))?;
        let size = size.max(1);
        let offset = block.used.next_multiple_of(align.max(4));
        if offset + size > block.page.size {
            return Err(Error::HeapFull);
        }
        block.used = offset + size;
        let buffer = Buffer { va: block.page.va + offset, pa: block.page.pa + offset, size };
        buffer.fill(0);
        Ok(buffer)
    }
}

/// Where a [`Memory`]'s allocation stood ([`Memory::mark`]), to go back to with
/// [`Memory::release`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mark {
    next: u32,
    cursors: [u32; HEAPS.len()],
}

/// GPU memory: a page directory with its tables, the physical region its pages come from, and
/// how far each heap is used.
pub struct Memory<'a> {
    mmu: Mmu<'a>,
    start: u32,
    next: u32,
    end: u32,
    cursors: [u32; HEAPS.len()],
}

impl<'a> Memory<'a> {
    /// Pages from `region` (`size` bytes, page-aligned, in DRAM's uncached view), mapped in
    /// `mmu`.
    pub fn new(mmu: Mmu<'a>, region: u32, size: u32) -> Result<Self, Error> {
        let end = region.checked_add(size).ok_or(Error::Region)?;
        if !(region as usize).is_multiple_of(PAGE_SIZE)
            || (region as usize) < soc::DRAM_BASE
            || end as usize > soc::DRAM_BASE + mmu::DRAM_UNCACHED_SIZE
            || end as usize > soc::DRAM_NS_END
        {
            return Err(Error::Region);
        }
        // Whatever the cached view of the region still holds must not be written back over
        // what is written through the uncached one.
        mmu::invalidate_dcache_range(region as usize, size as usize);
        Ok(Memory { mmu, start: region, next: region, end, cursors: HEAPS.map(|h| h.base) })
    }

    /// The page directory and its tables.
    pub fn mmu(&self) -> &Mmu<'a> {
        &self.mmu
    }

    /// Bytes of the region handed out.
    pub fn used(&self) -> u32 {
        self.next - self.start
    }

    /// Where allocation stands: what [`release`](Self::release) goes back to.
    pub fn mark(&self) -> Mark {
        Mark { next: self.next, cursors: self.cursors }
    }

    /// Hands back everything allocated or mapped since `mark`: its pages unmapped, the physical
    /// region and each heap used again from where they stood (a stack: a mark taken later is
    /// released first, or with this one). Returns the pages unmapped.
    ///
    /// For the GPU to see it: [`Mmu::sync`], and the BIF's caches invalidated with the next
    /// command (`SGXMKIF_CC_INVAL_BIF_PT | INVAL_BIF_SL`, as the kernel's
    /// `MMU_InvalidatePageTableCache` owes them; and `INVAL_DATA` before the GPU reads new
    /// contents at an address it read before). Nothing the GPU still uses may be in it: a
    /// render that reads it must be done, its context and target cleaned up first.
    ///
    /// # Panics
    ///
    /// If `mark` is ahead of where allocation stands (released already, or from another
    /// `Memory`).
    pub fn release(&mut self, mark: Mark) -> u32 {
        assert!(mark.next >= self.start && mark.next <= self.next, "a mark ahead of the allocation");
        let mut pages = 0;
        for (i, &from) in mark.cursors.iter().enumerate() {
            let to = self.cursors[i];
            assert!(from >= HEAPS[i].base && from <= to, "a mark ahead of the allocation");
            for va in (from..to).step_by(PAGE_SIZE) {
                if self.mmu.unmap(va).is_some() {
                    pages += 1;
                }
            }
            self.cursors[i] = from;
        }
        // Lines the cached view took of these pages (a buffer the CPU read through it) must
        // not come back over what is written through the uncached one next.
        mmu::invalidate_dcache_range(mark.next as usize, (self.next - mark.next) as usize);
        self.next = mark.next;
        pages
    }

    fn heap(&self, base: u32) -> Result<usize, Error> {
        HEAPS.iter().position(|h| h.base == base).ok_or(Error::NoHeap(base))
    }

    /// The next `pages` pages of the heap at `heap`, at a multiple of `align`.
    fn take_va(&mut self, heap: u32, pages: u32, align: u32) -> Result<u32, Error> {
        let index = self.heap(heap)?;
        let align = align.max(PAGE_SIZE as u32);
        let va = self.cursors[index].next_multiple_of(align);
        let va_end = va.checked_add(pages * PAGE_SIZE as u32).ok_or(Error::HeapFull)?;
        if va_end > HEAPS[index].base + HEAPS[index].size {
            return Err(Error::HeapFull);
        }
        self.cursors[index] = va_end;
        Ok(va)
    }

    /// `size` bytes (rounded up to pages) of the heap that starts at `heap`, at a multiple of
    /// `align`, mapped with the `PTE_*` flags in `flags`, zeroed.
    pub fn alloc(&mut self, heap: u32, size: u32, align: u32, flags: u32) -> Result<Buffer, Error> {
        let pages = size.max(1).div_ceil(PAGE_SIZE as u32);
        let va = self.take_va(heap, pages, align)?;
        let pa = self.next;
        let end = pa.checked_add(pages * PAGE_SIZE as u32).ok_or(Error::OutOfMemory)?;
        if end > self.end {
            return Err(Error::OutOfMemory);
        }
        self.next = end;
        for page in 0..pages {
            let offset = page * PAGE_SIZE as u32;
            self.mmu.map(va + offset, pa + offset, flags)?;
        }
        let buffer = Buffer { va, pa, size: pages * PAGE_SIZE as u32 };
        buffer.fill(0);
        Ok(Buffer { size, ..buffer })
    }

    /// [`alloc`](Self::alloc), filled with `blob`.
    pub fn alloc_blob(&mut self, heap: u32, blob: &[u8], align: u32, flags: u32) -> Result<Buffer, Error> {
        let buffer = self.alloc(heap, blob.len() as u32, align, flags)?;
        buffer.fill_from(blob);
        Ok(buffer)
    }

    /// [`alloc`](Self::alloc), filled with `words`.
    pub fn alloc_words(&mut self, heap: u32, words: &[u32], align: u32, flags: u32) -> Result<Buffer, Error> {
        let buffer = self.alloc(heap, 4 * words.len() as u32, align, flags)?;
        buffer.write_words(0, words);
        Ok(buffer)
    }

    /// Maps memory outside the region (a framebuffer of the display's, for one) into the heap
    /// at `heap`: `size` bytes from physical `pa`, a page boundary, in DRAM (the normal world's:
    /// up to [`soc::DRAM_NS_END`]). Not zeroed. Past DRAM's uncached view (its first GiB) the
    /// CPU cannot reach it through the [`Buffer`] ([`Buffer::read`] and the like panic): the
    /// GPU only.
    pub fn map_physical(&mut self, heap: u32, pa: u32, size: u32, flags: u32) -> Result<Buffer, Error> {
        let end = pa.checked_add(size).ok_or(Error::Region)?;
        if !(pa as usize).is_multiple_of(PAGE_SIZE) || (pa as usize) < soc::DRAM_BASE || end as usize > soc::DRAM_NS_END {
            return Err(Error::Region);
        }
        let pages = size.div_ceil(PAGE_SIZE as u32);
        let va = self.take_va(heap, pages, PAGE_SIZE as u32)?;
        for page in 0..pages {
            let offset = page * PAGE_SIZE as u32;
            self.mmu.map(va + offset, pa + offset, flags)?;
        }
        Ok(Buffer { va, pa, size })
    }
}
