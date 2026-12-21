//! Shared CP windows in a dedicated PCIe IOMMU domain.
//!
//! linux: link_device_pcie_iommu.c cpif_pcie_iommu_enable_regions.
//! Map the MSI window only for the PCIe transport. With separately
//! posted packet pages, map the prefix up to the packet buffer region.
//! Any secondary protection mechanism and stream attachments remain
//! with the host.
use crate::{Fault, Invalid, Result, error::adapter};
use hw::{DmaBuffer, Hal, dma::Remap, error::BusError};
use iommu::{
    Domain, Invalidate, Prot,
    lease::{Error as LeaseError, Lease, Mapping},
};

/// One caller-reserved window. Addresses may be non-identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Address in the endpoint's DMA space.
    pub iova: u64,
    /// Physical start of an authorized region.
    pub physical: u64,
    /// Length in bytes.
    pub bytes: u64,
    /// CPU-selected DMA access.
    pub permissions: Prot,
}
impl Region {
    /// Identity-mapped read/write RAM.
    pub const fn identity(base: u64, bytes: u64) -> Self {
        Self {
            iova: base,
            physical: base,
            bytes,
            permissions: Prot::RW,
        }
    }
    /// Limit a packet queue window to its control and descriptor
    /// prefix. The host maps and retires any following pages separately.
    pub const fn prefix(self, buffer_offset: u64) -> Option<Self> {
        if buffer_offset == 0 || buffer_offset > self.bytes {
            return None;
        }
        Some(Self {
            bytes: buffer_offset,
            ..self
        })
    }
    /// Check granularity, access and both address ranges.
    pub const fn valid(self, granule: u64, bits: u8) -> bool {
        self.entry().check(granule, bits).is_ok()
    }
    const fn entry(self) -> Mapping {
        Mapping {
            iova: self.iova,
            pa: self.physical,
            len: self.bytes,
            prot: self.permissions,
        }
    }
}
impl From<Region> for Mapping {
    fn from(r: Region) -> Self {
        r.entry()
    }
}
fn mapping_error<M: BusError, I: BusError>(e: LeaseError<M, I>) -> crate::Error {
    match e {
        LeaseError::Geometry | LeaseError::Releasing => Invalid::State.into(),
        LeaseError::Ownership(i) => Invalid::Region(i).into(),
        LeaseError::Map(i, e) | LeaseError::Unmap(i, e) => adapter(e, |k| Fault::Mapping(i, k)),
        LeaseError::Invalidate(_, e) => adapter(e, Fault::Invalidate),
    }
}
/// Transaction with a recoverable invalidation cursor. Retain until
/// [`Mappings::released`]. Keep all memory reserved while a table entry
/// or its outstanding invalidation may still be visible to the CP.
#[must_use]
pub struct Mappings<'a, D: Domain + ?Sized> {
    domain: &'a mut D,
    lease: Lease<'a, D::Flush, Region>,
}
impl<'a, D: Domain + ?Sized> Mappings<'a, D>
where
    D::Error: BusError,
{
    /// Check a nonempty IOVA-sorted region list without table writes.
    pub fn new(domain: &'a mut D, regions: &'a [Region]) -> Result<Self> {
        let granule = domain.page_sizes().granule().ok_or(Invalid::Region(0))?;
        let bits = domain.iova_bits();
        if regions.is_empty() {
            return Err(Invalid::Region(0).into());
        }
        let mut end = 0;
        for (i, r) in regions.iter().enumerate() {
            if !r.valid(granule, bits) || r.iova < end {
                return Err(Invalid::Region(i).into());
            }
            end = r.iova + r.bytes;
        }
        let lease = Lease::from_entries(domain, regions).map_err(|_| Invalid::Region(0))?;
        Ok(Self { domain, lease })
    }
    /// Mapped in software. Device visibility also requires a flush.
    pub const fn count(&self) -> usize {
        self.lease.mapped()
    }
    /// An invalidation must complete before another table operation.
    pub const fn pending(&self) -> bool {
        self.lease.pending()
    }
    /// All windows are device-visible.
    pub const fn ready(&self) -> bool {
        self.lease.active()
    }
    /// All owned regions are unmapped and reusable.
    pub const fn released(&self) -> bool {
        self.lease.is_clear()
    }
    /// Temporarily lend the active domain for disjoint mappings such
    /// as posted receive pages. Keep the static regions intact. Release
    /// those extra mappings and their flushes before [`Self::revoke`].
    pub fn active_domain(&mut self) -> Option<&mut D> {
        if self.ready() {
            Some(self.domain)
        } else {
            None
        }
    }
    /// Expose a physical RAM allocation at its active endpoint IOVA.
    /// Select a region by its position in the original list. Supply the
    /// result to the IPC or packet controller. The entire buffer must
    /// fit the selected window. Failure returns the original allocation.
    /// Quiesce or isolate every client before [`Self::revoke`].
    pub fn remap<B: DmaBuffer>(
        &self,
        index: usize,
        buffer: B,
    ) -> core::result::Result<Remap<B>, B> {
        self.lease.remap(self.domain, index, buffer)
    }
    /// Software translation for a mapped address.
    pub fn translate(&self, iova: u64) -> Option<u64> {
        self.domain.iova_to_phys(iova)
    }
    /// Install all remaining windows in order. On failure retry or
    /// call [`Self::revoke`]. Recover an interrupted invalidation
    /// provider before retrying the same record.
    pub async fn install<I: Invalidate<D::Flush> + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        inv: &mut I,
    ) -> Result<()>
    where
        I::Error: BusError,
    {
        self.lease
            .activate(h, self.domain, inv)
            .await
            .map_err(mapping_error)
    }
    /// After isolation or orderly DMA shutdown, remove in reverse order.
    /// Completion includes every required invalidation. Finish revocation
    /// before reinstalling. A changed, missing or unowned translation
    /// stops withdrawal before touching the affected extent.
    pub async fn revoke<I: Invalidate<D::Flush> + ?Sized>(
        &mut self,
        h: &(impl Hal + ?Sized),
        inv: &mut I,
    ) -> Result<()>
    where
        I::Error: BusError,
    {
        self.lease
            .release(h, self.domain, inv)
            .await
            .map_err(mapping_error)
    }
}
