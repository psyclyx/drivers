//! Device-visible memory: a bump allocator over a fixed region of RAM.
//!
//! An identity-mapped [`CoherentDma`] is correct as-is on both machines,
//! with `sync_for_*` no-ops:
//!
//! * aarch64 `virt`: the MMU is off, so every data access is Device-nGnRnE
//!   and the CPU's view of RAM is the device's view (with boot-qemu's
//!   `mmu` feature the region is mapped Normal Non-cacheable). Cacheable
//!   DMA would need `dc civac`/`dc ivac` in those hooks.
//! * x86 q35: PCI DMA is cache-coherent (the host bridge snoops the CPU
//!   caches), so `dma_alloc_coherent()` on x86 is ordinary write-back RAM.
//!
//! The region is `__dma_start..__dma_end` from the boot crate's linker
//! script, 2 MiB aligned and placed after the stack(s). Nothing is ever
//! freed: a boot-time test harness has no reason to.

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::BusAddr;

/// Bump allocator handing out [`CoherentDma`] buffers.
pub struct BumpDma {
    start: usize,
    next: usize,
    end: usize,
}

impl BumpDma {
    /// Manage `start..end`.
    ///
    /// # Safety
    ///
    /// The range must be RAM that is identity-mapped on the bus, not used by
    /// anything else for the allocator's lifetime, and 4 KiB aligned.
    pub const unsafe fn new(start: usize, end: usize) -> Self {
        Self {
            start,
            next: start,
            end,
        }
    }

    /// Allocate `len` bytes aligned to `align` (a power of two), zeroed.
    /// Returns `None` when the region is exhausted.
    pub fn alloc(&mut self, len: usize, align: usize) -> Option<CoherentDma> {
        debug_assert!(align.is_power_of_two());
        let align = align.max(1);
        let base = self.next.checked_next_multiple_of(align)?;
        let end = base.checked_add(len)?;
        if end > self.end {
            return None;
        }
        self.next = end;
        let ptr = base as *mut u8;
        // SAFETY: `base..end` is inside the region `new` was promised, has
        // never been handed out before (the cursor only moves forward), and
        // no device has been told about it yet.
        unsafe { core::ptr::write_bytes(ptr, 0, len) };
        // SAFETY: the memory is valid, writable and exclusively ours from
        // this point on; the bus address equals the CPU address because
        // neither machine has an IOMMU here and the map is an identity map.
        Some(unsafe { CoherentDma::new(ptr, len, BusAddr(base as u64)) })
    }

    /// Allocate `len` bytes on a 4 KiB boundary.
    pub fn alloc_pages(&mut self, len: usize) -> Option<CoherentDma> {
        self.alloc(len, 4096)
    }

    /// Bytes handed out so far.
    pub fn used(&self) -> usize {
        self.next - self.start
    }

    /// Bytes still available (ignoring alignment padding).
    pub fn remaining(&self) -> usize {
        self.end - self.next
    }

    /// First address of the region.
    pub const fn start(&self) -> usize {
        self.start
    }

    /// One past the last address of the region.
    pub const fn end(&self) -> usize {
        self.end
    }
}
