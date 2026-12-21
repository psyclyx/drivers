//! Reference IOMMU for testing DMA clients. Models one outstanding
//! invalidation and distinguishes CPU page-table updates from device
//! visibility. Restore a consistent channel before retry after a fault.
#![forbid(unsafe_code)]
mod capture;
pub use capture::{CaptureError, dma_pages};

use core::time::Duration;
use hw::{Barrier, Hal, Kind};
use iommu::{Access, Domain, Invalidate, PageSizes, Prot};
use std::collections::BTreeMap;
type Mappings = BTreeMap<u64, (u64, u64, Prot)>;

fn lookup(maps: &Mappings, iova: u64) -> Option<(u64, Prot)> {
    let (&start, &(base, len, prot)) = maps.range(..=iova).next_back()?;
    let offset = iova - start;
    (offset < len).then(|| (base + offset, prot))
}
/// Model IOMMU flush.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flush {
    /// Base of affected mapping.
    pub iova: u64,
    /// Set on unmap.
    pub release: bool,
}
/// Independent map table and outstanding invalidation tracking.
pub struct Space {
    /// Live address translations.
    pub maps: Mappings,
    visible: Mappings,
    pages: PageSizes,
    bits: u8,
    caches_invalid: bool,
    /// Completed flushes.
    pub done: Vec<Flush>,
    /// Fail one map at this call number, zero based.
    pub fail: Option<usize>,
    /// Fail one unmap before changing the table.
    pub reject_unmap: bool,
    pending: Option<Flush>,
    calls: usize,
}
impl Default for Space {
    fn default() -> Self {
        Self::new(PageSizes::SZ_4K, 32, true)
    }
}
impl Space {
    /// Configure supported pages, input width and whether new mappings
    /// need a completed invalidation to become visible to DMA.
    pub fn new(pages: PageSizes, bits: u8, caches_invalid: bool) -> Self {
        Self {
            maps: Mappings::new(),
            visible: Mappings::new(),
            pages,
            bits,
            caches_invalid,
            done: Vec::new(),
            fail: None,
            reject_unmap: false,
            pending: None,
            calls: 0,
        }
    }
    /// The outstanding invalidation, retained across cancellation.
    pub const fn pending(&self) -> Option<Flush> {
        self.pending
    }
    /// Address reachable by DMA with these permissions, including stale
    /// translations between unmap and its completed invalidation.
    pub fn translate(&self, iova: u64, access: Access) -> Option<u64> {
        let (address, p) = lookup(&self.visible, iova)?;
        p.contains(match access {
            Access::Read => Prot::READ,
            Access::Write => Prot::WRITE,
        })
        .then_some(address)
    }
}
impl Domain for Space {
    type Error = Kind;
    type Flush = Flush;
    fn page_sizes(&self) -> PageSizes {
        self.pages
    }
    fn iova_bits(&self) -> u8 {
        self.bits
    }
    fn map<B: Barrier + ?Sized>(
        &mut self,
        _: &B,
        iova: u64,
        pa: u64,
        len: u64,
        p: Prot,
    ) -> Result<Option<Flush>, Kind> {
        assert!(self.pending.is_none());
        let granule = self.pages.granule().ok_or(Kind::Invalid)?;
        if !(1..=64).contains(&self.bits)
            || !p.grants_access()
            || len == 0
            || ![iova, pa, len].iter().all(|v| v.is_multiple_of(granule))
            || pa.checked_add(len).is_none()
            || iova.checked_add(len).is_none()
            || (self.bits < 64 && iova + len > 1 << self.bits)
        {
            return Err(Kind::Invalid);
        }
        self.calls += 1;
        if self.fail == Some(self.calls - 1) {
            return Err(Kind::Device);
        }
        if self
            .maps
            .iter()
            .any(|(&old, &(_, size, _))| old < iova + len && iova < old + size)
        {
            return Err(Kind::Invalid);
        }
        self.maps.insert(iova, (pa, len, p));
        if !self.caches_invalid {
            self.visible.insert(iova, (pa, len, p));
            return Ok(None);
        }
        self.pending = Some(Flush {
            iova,
            release: false,
        });
        Ok(self.pending)
    }
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush, Kind> {
        assert!(self.pending.is_none());
        if self.reject_unmap {
            self.reject_unmap = false;
            return Err(Kind::Device);
        }
        if self.maps.get(&iova).is_none_or(|&(_, n, _)| n != len) {
            return Err(Kind::Invalid);
        }
        self.maps.remove(&iova);
        let f = Flush {
            iova,
            release: true,
        };
        self.pending = Some(f);
        Ok(f)
    }
    fn flushed(&mut self, flush: Flush) {
        assert_eq!(self.pending.take(), Some(flush));
        if flush.release {
            assert!(self.visible.remove(&flush.iova).is_some());
        } else {
            self.visible.insert(flush.iova, self.maps[&flush.iova]);
        }
        self.done.push(flush);
    }
    fn iova_to_phys(&self, iova: u64) -> Option<u64> {
        lookup(&self.maps, iova).map(|(pa, _)| pa)
    }
}
/// TLB invalidation channel.
#[derive(Default)]
pub struct Channel {
    /// Delay before an invalidation completes.
    pub delay: Duration,
    /// Fail the next invalidation.
    pub fail: bool,
    /// Completed invalidations.
    pub log: Vec<Flush>,
}
impl Invalidate<Flush> for Channel {
    type Error = Kind;
    async fn invalidate<H: Hal + ?Sized>(&mut self, h: &H, flush: &Flush) -> Result<(), Kind> {
        if !self.delay.is_zero() {
            hw::wait::delay(h, self.delay).await;
        }
        if self.fail {
            self.fail = false;
            return Err(Kind::Device);
        }
        self.log.push(*flush);
        Ok(())
    }
}
