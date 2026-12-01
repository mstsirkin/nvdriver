//! Operating-system side of the RM API memory objects on the driver's own nodes
//! (`rmapi::memory::OsMemory`), backed by `kernel-open/nvidia/rmapi_node.c`.
//!
//! No hardware is touched: pages come from the kernel's page allocator and are mapped into
//! the CPU's address spaces only. What the original additionally does for the GPU (DMA/IOMMU
//! mapping of pages, page-table memory, BAR1 mappings, the cache flush registers) is
//! answered NOT_SUPPORTED or is a no-op here; each method says which.
//!
//! The provider holds no state. Allocations are records the C side keeps (bounded in total
//! pages) and names by a token; every call runs with the node mutex held.
use nv_rs_abi::NvStatus;
use nv_rs_core::rmapi::memory::{MappingContext, OsMemory, OsToken, UserdMap};
use nv_rs_core::rmapi::status;

extern "C" {
    #[cfg(not(nv_rs_edu_guest))]
    fn nv_rs_rmapi_os_map_userd(
        owner: u64, gpu: u32, offset: u64, length: u64, descriptor: i32,
        protection: u32, address: *mut u64,
    ) -> u32;
    fn nv_rs_rmapi_os_alloc_pages(
        count: u64,
        page: u64,
        contiguous: bool,
        cache: u32,
        token: *mut u64,
    ) -> u32;
    fn nv_rs_rmapi_os_free_pages(token: u64);
    fn nv_rs_rmapi_os_lock_user_pages(
        address: u64,
        count: u64,
        writable: bool,
        token: *mut u64,
    ) -> u32;
    fn nv_rs_rmapi_os_unlock_user_pages(token: u64);
    fn nv_rs_rmapi_os_kernel_map(token: u64, size: u64) -> u32;
    fn nv_rs_rmapi_os_kernel_unmap(token: u64);
    fn nv_rs_rmapi_os_user_map(
        token: u64,
        page_index: u64,
        page_offset: u32,
        address: *mut u64,
    ) -> u32;
    fn nv_rs_rmapi_os_match_offset(token: u64, address: u64, page_index: *mut u64) -> u32;
    fn nv_rs_rmapi_os_add_context(
        descriptor: i32,
        protection: u32,
        token: u64,
        page_index: u64,
        caching: u32,
    ) -> u32;
    fn nv_rs_rmapi_os_map_register(
        offset: u64,
        length: u64,
        write_only: bool,
        descriptor: i32,
        address: *mut u64,
    ) -> u32;
    fn nv_rs_rmapi_os_map_video(
        offset: u64,
        length: u64,
        descriptor: i32,
        address: *mut u64,
    ) -> u32;
    fn nv_rs_rmapi_os_kernel_write(
        token: u64,
        offset: u64,
        bytes: *const u8,
        length: usize,
    ) -> u32;
    fn nv_rs_rmapi_os_flush_gpu_cache();
    fn nv_rs_rmapi_os_ctl_fd_owner(descriptor: i32) -> u64;
}

/// The kernel's memory services for the RM API nodes. Use only under the node mutex.
pub struct KernelOs;

impl OsMemory for KernelOs {
    /// One zeroed kernel page per 4 KiB page. Big and huge granules and contiguous runs of
    /// more than one page are NOT_SUPPORTED; past the node's page budget NO_MEMORY (0x51).
    /// The cache type is recorded only: the pages keep the kernel's cached attribute.
    fn alloc_pages(
        &mut self,
        _gpu: u32,
        count: u64,
        page: u64,
        contiguous: bool,
        cache: u32,
        _node: i32,
    ) -> Result<OsToken, NvStatus> {
        let mut token = 0u64;
        // SAFETY: the out pointer is a live local; the caller holds the node mutex.
        match unsafe { nv_rs_rmapi_os_alloc_pages(count, page, contiguous, cache, &mut token) } {
            0 => Ok(token),
            error => Err(NvStatus(error)),
        }
    }
    /// Drops the object's hold on the pages. A file that carries a mapping context of the
    /// allocation keeps the record, and user mappings keep their pages, until they go.
    fn free_pages(&mut self, _gpu: u32, pages: OsToken, _: u64, _: bool, _: u32) {
        // SAFETY: tokens are looked up, not dereferenced; node mutex held.
        unsafe { nv_rs_rmapi_os_free_pages(pages) }
    }
    /// A kernel mapping of the whole allocation (the page's own address for one page,
    /// `vmap` for more).
    fn kernel_map(&mut self, _gpu: u32, pages: OsToken, size: u64) -> Result<(), NvStatus> {
        // SAFETY: as for `free_pages`.
        match unsafe { nv_rs_rmapi_os_kernel_map(pages, size) } {
            0 => Ok(()),
            error => Err(NvStatus(error)),
        }
    }
    fn kernel_unmap(&mut self, _gpu: u32, pages: OsToken) {
        // SAFETY: as for `free_pages`.
        unsafe { nv_rs_rmapi_os_kernel_unmap(pages) }
    }
    /// As the original's open layer: the physical address of the page plus the offset.
    /// Nothing is mapped until the process calls mmap on the file of the mapping context.
    fn user_map(
        &mut self,
        pages: OsToken,
        page_index: u64,
        page_offset: u32,
        _size: u64,
        _protection: u32,
    ) -> Result<u64, NvStatus> {
        let mut address = 0u64;
        // SAFETY: the out pointer is a live local; node mutex held.
        match unsafe { nv_rs_rmapi_os_user_map(pages, page_index, page_offset, &mut address) } {
            0 => Ok(address),
            error => Err(NvStatus(error)),
        }
    }
    /// Nothing to undo on Linux (`nv_free_user_mapping` is empty).
    fn user_unmap(&mut self, _: OsToken, _: u64) {}
    fn match_offset(&mut self, pages: OsToken, address: u64) -> Option<u64> {
        let mut index = 0u64;
        // SAFETY: the out pointer is a live local; node mutex held.
        (unsafe { nv_rs_rmapi_os_match_offset(pages, address, &mut index) } == 0).then_some(index)
    }
    /// Stores the context in the control file the descriptor names, for its mmap handler.
    fn add_context(&mut self, context: &MappingContext) -> NvStatus {
        // SAFETY: plain values; node mutex held; the C side takes and drops its own
        // reference to the file.
        NvStatus(unsafe {
            nv_rs_rmapi_os_add_context(
                context.descriptor,
                context.protection,
                context.pages,
                context.page_index,
                context.caching,
            )
        })
    }
    /// Pins user-space pages for class 0x71 (`NV01_MEMORY_SYSTEM_OS_DESCRIPTOR`).
    fn lock_user_pages(
        &mut self,
        address: u64,
        count: u64,
        writable: bool,
    ) -> Result<OsToken, NvStatus> {
        let mut token = 0u64;
        // SAFETY: out pointer is a live local; caller holds the node mutex.
        match unsafe { nv_rs_rmapi_os_lock_user_pages(address, count, writable, &mut token) } {
            0 => Ok(token),
            error => Err(NvStatus(error)),
        }
    }
    fn unlock_user_pages(&mut self, pages: OsToken, _: u64, _: bool) {
        // SAFETY: tokens are looked up, not dereferenced; node mutex held.
        unsafe { nv_rs_rmapi_os_unlock_user_pages(pages) }
    }
    fn lookup_user_io(&mut self, _: u64, _: u64) -> NvStatus {
        status::NOT_SUPPORTED
    }
    fn register_user_pages(
        &mut self,
        _gpu: u32,
        lock: OsToken,
        _pages: u64,
        _writable: bool,
    ) -> Result<OsToken, NvStatus> {
        Ok(lock)
    }
    fn unregister_user_pages(&mut self, _: u32, _: OsToken, _: u64) {}
    /// Page-table reservations for RM-managed virtual ranges (`NV50_MEMORY_VIRTUAL`):
    /// page tables are backed lazily by the runtime MMU/engine layer.
    fn reserve_page_tables(&mut self, _: u32, _: u64, _: u64) -> NvStatus {
        status::OK
    }
    /// Counts the request and touches nothing. The original writes 1 to BAR0 0x70000,
    /// 0x70010 and 0x70004 and polls each; that needs the GPU's register mapping.
    fn flush_gpu_cache(&mut self, _gpu: u32) {
        // SAFETY: no arguments; node mutex held.
        unsafe { nv_rs_rmapi_os_flush_gpu_cache() }
    }
    fn ctl_fd_owner(&self, fd: i32) -> Option<u64> {
        // SAFETY: node mutex held; C helper validates fd via fget/fput.
        let owner = unsafe { nv_rs_rmapi_os_ctl_fd_owner(fd) };
        (owner != 0).then_some(owner)
    }
    /// BAR1 video-memory mapping (`0x40` video memory / USERD).
    fn map_video(
        &mut self,
        gpu: u32,
        offset: u64,
        length: u64,
        descriptor: i32,
    ) -> Result<u64, NvStatus> {
        let mut address = 0u64;
        #[cfg(not(nv_rs_edu_guest))]
        let bar1_offset = super::bar1_video_offset(gpu, offset).ok_or(status::NOT_SUPPORTED)?;
        #[cfg(nv_rs_edu_guest)]
        let bar1_offset = {
            let _ = gpu;
            offset
        };
        match unsafe { nv_rs_rmapi_os_map_video(bar1_offset, length, descriptor, &mut address) } {
            0 => Ok(address),
            error => Err(NvStatus(error)),
        }
    }
    fn unmap_video(&mut self, _: u32, _: u64) {}
    fn map_userd(&mut self, mapping: &UserdMap) -> Result<u64, NvStatus> {
        #[cfg(nv_rs_edu_guest)]
        {
            let _ = mapping;
            Err(status::NOT_SUPPORTED)
        }
        #[cfg(not(nv_rs_edu_guest))]
        {
            let slot = super::gp107_userd_bar1(mapping.gpu, mapping.chid)
                .ok_or(status::NOT_SUPPORTED)?;
            let offset = slot.checked_add(mapping.offset).ok_or(status::INVALID_ADDRESS)?;
            let mut address = 0;
            match unsafe {
                nv_rs_rmapi_os_map_userd(
                    mapping.owner, mapping.gpu, offset, mapping.length, mapping.descriptor,
                    mapping.protection, &mut address,
                )
            } {
                0 => Ok(address),
                error => Err(NvStatus(error)),
            }
        }
    }
    /// BAR0 register-window mapping (`0xc361` usermode doorbell, `0x90e6` PMC page).
    fn map_register(
        &mut self,
        _gpu: u32,
        offset: u64,
        length: u64,
        write_only: bool,
        descriptor: i32,
    ) -> Result<u64, NvStatus> {
        let mut address = 0u64;
        // SAFETY: out pointer is a live local; node mutex is held.
        match unsafe {
            nv_rs_rmapi_os_map_register(offset, length, write_only, descriptor, &mut address)
        } {
            0 => Ok(address),
            error => Err(NvStatus(error)),
        }
    }
    fn unmap_register(&mut self, _: u32, _: u64) {}
    fn kernel_write(
        &mut self,
        _gpu: u32,
        pages: OsToken,
        offset: u64,
        bytes: &[u8],
    ) -> NvStatus {
        NvStatus(unsafe {
            nv_rs_rmapi_os_kernel_write(pages, offset, bytes.as_ptr(), bytes.len())
        })
    }
}
