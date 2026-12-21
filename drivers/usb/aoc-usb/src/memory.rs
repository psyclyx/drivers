//! Google xHCI coherent SRAM and DRAM reservations.
//!
//! linux: soc/gs/drivers/usb/host/xhci-goog-dma.c and
//! aoc/usb/xhci_hooks_impl_whi.c usb_audio_offload_init.
//! The host owns physical reservations, cache attributes and domain
//! attachment. Configure an [`iommu::lease::Lease`] over the full mapping
//! slice, including any additional buffer windows. Only the first two
//! windows supply descriptor pages. Keep the same device addresses for
//! the xHCI host and the always-on processor.
//!
//! Use one [`Pools`] owner per exclusive set of physical windows. Keep
//! its bitmap and all mappings alive while reservations are outstanding.
//! The host supplies typed DMA buffers for the reserved extents. Drop all
//! derived views after both DMA masters are quiescent, then return the
//! reservations before withdrawing the mappings.

use crate::{Invalid, Result, wire::TRBS_PER_SEGMENT};
use hw::{
    BusAddr, DmaBuffer, Segment,
    dma::{Remap, View},
};
use iommu::{Prot, lease::Mapping};

const SEGMENT: u32 = TRBS_PER_SEGMENT * 16;

/// One identity-mapped coherent window with Linux USB permissions.
#[must_use]
pub const fn identity(segment: Segment) -> Mapping {
    Mapping {
        iova: segment.addr.0,
        pa: segment.addr.0,
        len: segment.len as u64,
        prot: Prot::RW,
    }
}

/// Order of coherent memory preference.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bank {
    /// Internal SRAM.
    Sram,
    /// External DRAM fallback.
    Dram,
}

/// One live, non-cloneable page reservation. Return to the owner's
/// [`Pools::release`] after DMA quiescence. Dropping a reservation does
/// not mark its memory available.
#[derive(Debug)]
#[must_use]
pub struct Reservation {
    bank: Bank,
    region: Mapping,
    offset: u32,
    page: u32,
    capacity: u32,
    bytes: u32,
}
impl Reservation {
    /// Where the host should obtain backing storage.
    pub const fn bank(&self) -> Bank {
        self.bank
    }
    /// Byte offset within that bank.
    pub const fn offset(&self) -> u32 {
        self.offset
    }
    /// Complete reserved length, rounded to a power of two pages.
    pub const fn capacity(&self) -> u32 {
        self.capacity
    }
    /// Physical location and requested length.
    pub const fn physical(&self) -> Segment {
        Segment::new(BusAddr(self.region.pa + self.offset as u64), self.bytes)
    }
    /// xHCI and AoC visible location and requested length.
    pub const fn device(&self) -> Segment {
        Segment::new(BusAddr(self.region.iova + self.offset as u64), self.bytes)
    }
    /// Borrow the physical backing for this allocation. The caller
    /// supplies either the whole bank or a subrange containing the
    /// requested bytes. The returned view is zeroed, synchronized and
    /// exposes the already installed device address. Never reinitialize a
    /// range while a device can still read or write it.
    pub fn initialize<'a, D: DmaBuffer + ?Sized>(
        &'a mut self,
        memory: &'a mut D,
    ) -> Result<Remap<View<'a, D>>> {
        let offset = self
            .physical()
            .addr
            .0
            .checked_sub(memory.bus_addr().0)
            .and_then(|x| usize::try_from(x).ok())
            .ok_or(Invalid::Memory)?;
        let bytes = self.bytes as usize;
        let view =
            View::aligned(memory, offset, bytes, u64::from(self.page)).ok_or(Invalid::Memory)?;
        let mut buf = Remap::new(view, self.device().addr).map_err(|_| Invalid::Memory)?;
        buf.zero(0, bytes);
        buf.sync_for_device(0, bytes);
        Ok(buf)
    }
}

fn rounded(bytes: u32, page: u32) -> Option<u32> {
    if bytes == 0 {
        return None;
    }
    bytes.max(page).checked_next_power_of_two()
}

fn available(bitmap: &[u64], first: usize, end: usize, want: bool) -> bool {
    (first..end).all(|i| ((bitmap[i / 64] & (1 << (i % 64))) != 0) == want)
}
fn toggle(bitmap: &mut [u64], first: usize, end: usize) {
    for i in first..end {
        bitmap[i / 64] ^= 1 << (i % 64);
    }
}

/// Page bitmap over two host-owned coherent regions. The order of the
/// mapping slice is SRAM, DRAM, then zero or more additional windows
/// which are mapped into the same aperture but never handed out here.
#[must_use]
pub struct Pools<'a> {
    windows: &'a [Mapping],
    page: u32,
    bitmap: &'a mut [u64],
}
impl<'a> Pools<'a> {
    /// Validate disjoint DMA and physical windows and return the exact
    /// number of u64 words needed for a one-bit-per-page bitmap.
    pub fn words(windows: &[Mapping], page: u32) -> Result<usize> {
        if windows.len() < 2 || !page.is_power_of_two() || page < SEGMENT {
            return Err(Invalid::Memory.into());
        }
        for (i, &r) in windows.iter().enumerate() {
            if r.iova == 0
                || !r.prot.contains(Prot::RW)
                || r.prot.contains(Prot::MMIO)
                || (i < 2 && r.len > u64::from(u32::MAX))
                || r.check(u64::from(page), 64).is_err()
                || windows[..i]
                    .iter()
                    .any(|&p| p.overlaps(r) || (p.pa < r.pa + r.len && r.pa < p.pa + p.len))
            {
                return Err(Invalid::Memory.into());
            }
        }
        let pages = (windows[0].len + windows[1].len) / u64::from(page);
        Ok((pages as usize).div_ceil(64))
    }
    /// Initialize caller bookkeeping without modifying either DMA region.
    /// Require all users of a previous instance to have released their
    /// mappings and memory before initializing the same storage.
    pub fn new(windows: &'a [Mapping], page: u32, bitmap: &'a mut [u64]) -> Result<Self> {
        let words = Self::words(windows, page)?;
        let bitmap = bitmap.get_mut(..words).ok_or(Invalid::Buffer)?;
        bitmap.fill(0);
        Ok(Self {
            windows,
            page,
            bitmap,
        })
    }
    /// Full domain mapping plan, including any non-allocatable regions.
    pub const fn mappings(&self) -> &'a [Mapping] {
        self.windows
    }
    /// No descriptor storage remains outstanding.
    pub fn is_clear(&self) -> bool {
        self.bitmap.iter().all(|&x| x == 0)
    }
    fn region(&self, bank: Bank) -> (Mapping, usize) {
        match bank {
            Bank::Sram => (self.windows[0], 0),
            Bank::Dram => (
                self.windows[1],
                (self.windows[0].len / u64::from(self.page)) as usize,
            ),
        }
    }
    /// Reserve descriptor, context or event storage. Each allocation
    /// starts on an order-aligned page number within its own bank.
    pub fn reserve(&mut self, bytes: usize) -> Result<Reservation> {
        self.find(u32::try_from(bytes).map_err(|_| Invalid::Memory)?, false)
    }
    /// Reserve one contiguous transfer ring for AoC offload. Require
    /// every TRB address to fit the firmware's 32-bit address field.
    pub fn reserve_ring(&mut self, segments: u32) -> Result<Reservation> {
        let bytes = segments.checked_mul(SEGMENT).ok_or(Invalid::Ring)?;
        if bytes == 0 {
            return Err(Invalid::Ring.into());
        }
        self.find(bytes, true)
    }
    fn find(&mut self, bytes: u32, low: bool) -> Result<Reservation> {
        let capacity = rounded(bytes, self.page).ok_or(Invalid::Memory)?;
        let count = (capacity / self.page) as usize;
        for bank in [Bank::Sram, Bank::Dram] {
            let (region, start) = self.region(bank);
            for index in 0..(region.len as u32 / capacity) {
                let offset = index * capacity;
                if low && region.iova + u64::from(offset) + u64::from(bytes) > 1 << 32 {
                    break;
                }
                let first = start + index as usize * count;
                if available(self.bitmap, first, first + count, false) {
                    toggle(self.bitmap, first, first + count);
                    return Ok(Reservation {
                        bank,
                        region,
                        offset,
                        page: self.page,
                        capacity,
                        bytes,
                    });
                }
            }
        }
        Err(Invalid::Pages.into())
    }
    /// Return a reservation after both masters have stopped using it.
    /// A wrong pool leaves its bitmap and the supplied token intact.
    pub fn release(&mut self, r: Reservation) -> core::result::Result<(), Reservation> {
        let (region, start) = self.region(r.bank);
        if region != r.region || r.page != self.page {
            return Err(r);
        }
        let first = start + (r.offset / self.page) as usize;
        let end = first + (r.capacity / self.page) as usize;
        if !available(self.bitmap, first, end, true) {
            return Err(r);
        }
        toggle(self.bitmap, first, end);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn coherent_page_orders() {
    let bytes: u32 = kani::any();
    let page = 1u32 << kani::any::<u8>().clamp(12, 31);
    if let Some(capacity) = rounded(bytes, page) {
        assert!(capacity.is_power_of_two() && capacity >= page && capacity >= bytes);
        assert!(bytes != 0 && (capacity == page || capacity / 2 < bytes));
    } else {
        assert!(bytes == 0 || bytes > (1 << 31));
    }
}
