//! Ordered ownership of a fixed set of mappings in one I/O address space.
//!
//! Reserve the IOVAs and backing pages in the host allocator first.
//! Use the same domain and invalidation channel throughout. Keep the
//! reservation exclusive, including during recovery. Other clients may
//! use disjoint ranges when this domain has no outstanding flush.
//!
//! Do not publish the addresses until [`Lease::activate`] succeeds.
//! Quiesce or isolate all users before [`Lease::release`]. A rejected
//! map has no effects according to the [`Domain`] contract. Earlier
//! successful edits remain owned, so explicit release can unwind exactly
//! those ranges. Keep the lease alive until [`Lease::is_clear`].
//!
//! linux: drivers/iommu/iommu.c iommu_map, iommu_unmap, iommu_iotlb_sync.

use crate::{Domain, Invalidate, Prot, inv};
use hw::{BusAddr, DmaBuffer, Hal, Kind, dma::Remap, error::BusError};

/// Caller-authorized page range with contiguous physical backing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mapping {
    /// First byte in the device's I/O address space.
    pub iova: u64,
    /// Physical address corresponding to `iova`.
    pub pa: u64,
    /// Number of bytes.
    pub len: u64,
    /// Access rights and memory attributes for the entire mapping.
    pub prot: Prot,
}

/// Invalid plan detected without touching any tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A plan must contain at least one range.
    Empty,
    /// No valid page granule or I/O address width.
    Geometry,
    /// Empty, wrapping or outside the aperture.
    Range,
    /// Address offsets differ or extents are not page aligned.
    Alignment,
    /// Missing device access or conflicting cache and device attributes.
    Attributes,
    /// Two entries overlap in the device's address space.
    Overlap,
}
impl BusError for Invalid {
    fn bus_kind(&self) -> Kind {
        Kind::Invalid
    }
}

impl Mapping {
    /// Empty array slot. Do not include in the submitted slice.
    pub const EMPTY: Self = Self {
        iova: 0,
        pa: 0,
        len: 0,
        prot: Prot::NONE,
    };

    /// Round a byte interval outward to whole pages. The caller must
    /// authorize the complete rounded range, including any neighboring
    /// bytes in the first and last pages. Base offsets must match.
    pub fn cover(iova: u64, pa: u64, len: u64, prot: Prot, granule: u64) -> Result<Self, Invalid> {
        if !granule.is_power_of_two() {
            return Err(Invalid::Geometry);
        }
        if len == 0 {
            return Err(Invalid::Range);
        }
        let mask = granule - 1;
        let offset = iova & mask;
        if offset != pa & mask {
            return Err(Invalid::Alignment);
        }
        let len = offset
            .checked_add(len)
            .and_then(|n| n.checked_add(mask))
            .ok_or(Invalid::Range)?
            & !mask;
        let m = Self {
            iova: iova & !mask,
            pa: pa & !mask,
            len,
            prot,
        };
        m.check(granule, 64)?;
        Ok(m)
    }
    /// Check both memory attributes and domain geometry.
    pub fn validate(&self, d: &(impl Domain + ?Sized)) -> Result<(), Invalid> {
        self.check(
            d.page_sizes().granule().ok_or(Invalid::Geometry)?,
            d.iova_bits(),
        )
    }
    /// Validate against the page granule and input address width
    /// before constructing or borrowing the corresponding domain.
    pub const fn check(self, granule: u64, bits: u8) -> Result<(), Invalid> {
        if bits == 0 || bits > 64 || !granule.is_power_of_two() {
            return Err(Invalid::Geometry);
        }
        if !self.prot.grants_access() || self.prot.contains(Prot::CACHE.with(Prot::MMIO)) {
            return Err(Invalid::Attributes);
        }
        if self.len == 0
            || self.iova.checked_add(self.len).is_none()
            || self.pa.checked_add(self.len).is_none()
            || (bits < 64 && self.iova + self.len > 1u64 << bits)
        {
            return Err(Invalid::Range);
        }
        if (self.iova | self.pa | self.len) & (granule - 1) != 0 {
            return Err(Invalid::Alignment);
        }
        Ok(())
    }
    /// True if two nonempty IOVA intervals have a common byte.
    #[must_use]
    pub const fn overlaps(self, other: Self) -> bool {
        if self.len == 0 || other.len == 0 {
            return false;
        }
        if self.iova <= other.iova {
            other.iova - self.iova < self.len
        } else {
            self.iova - other.iova < other.len
        }
    }
    pub(crate) fn dma_address(self, physical: u64, bytes: u64) -> Option<BusAddr> {
        if bytes == 0 || self.prot.contains(Prot::MMIO) {
            return None;
        }
        let offset = physical.checked_sub(self.pa)?;
        if offset.checked_add(bytes)? > self.len {
            return None;
        }
        physical.checked_add(bytes)?;
        let iova = self.iova.checked_add(offset)?;
        iova.checked_add(bytes)?;
        Some(BusAddr(iova))
    }
    // A stale reservation or wrong domain can point to different pages.
    // Check every granule before withdrawing the extent.
    fn matches(self, d: &(impl Domain + ?Sized), granule: u64) -> bool {
        let mut offset = 0;
        while offset < self.len {
            if d.iova_to_phys(self.iova + offset) != Some(self.pa + offset) {
                return false;
            }
            offset += granule;
        }
        true
    }
}

/// The index in each provider error is relative to the supplied slice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<M, I> {
    /// Domain geometry changed while the lease was retained.
    Geometry,
    /// Finish an interrupted withdrawal before activating again.
    Releasing,
    /// A previously installed physical translation no longer matches.
    Ownership(usize),
    /// A map was refused without changing the domain.
    Map(usize, M),
    /// An unmap was refused without changing the domain.
    Unmap(usize, M),
    /// Pending invalidation retained for retry.
    Invalidate(usize, I),
}
impl<M: BusError, I: BusError> BusError for Error<M, I> {
    fn bus_kind(&self) -> Kind {
        match self {
            Self::Map(_, e) | Self::Unmap(_, e) => e.bus_kind(),
            Self::Invalidate(_, e) => e.bus_kind(),
            Self::Geometry | Self::Ownership(_) | Self::Releasing => Kind::Invalid,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Installing,
    Releasing,
    Retiring,
}

/// Fixed plan and durable progress across errors and cancellation.
/// This owner never edits tables when dropped.
#[derive(Debug)]
#[must_use]
pub struct Lease<'a, F, E = Mapping> {
    plan: &'a [E],
    granule: u64,
    bits: u8,
    phase: Phase,
    owned: usize,
    pending: Option<F>,
}

impl<'a, F> Lease<'a, F> {
    /// Validate a nonempty list in installation order. The domain
    /// atomically rejects any collision with a pre-existing mapping
    /// when [`Self::activate`] submits that entry.
    pub fn new(
        d: &(impl Domain<Flush = F> + ?Sized),
        plan: &'a [Mapping],
    ) -> Result<Self, Invalid> {
        Self::from_entries(d, plan)
    }
}
impl<'a, F, E: Copy + Into<Mapping>> Lease<'a, F, E> {
    /// Borrow a plan in the caller's own record format. Conversion to
    /// [`Mapping`] must be pure and yield the same value every time for
    /// the lifetime of this lease, including rollback after failure.
    /// The records are validated in place without requiring scratch.
    pub fn from_entries(
        d: &(impl Domain<Flush = F> + ?Sized),
        plan: &'a [E],
    ) -> Result<Self, Invalid> {
        if plan.is_empty() {
            return Err(Invalid::Empty);
        }
        let granule = d.page_sizes().granule().ok_or(Invalid::Geometry)?;
        let bits = d.iova_bits();
        for (i, &entry) in plan.iter().enumerate() {
            let m = entry.into();
            m.check(granule, bits)?;
            if plan[..i]
                .iter()
                .any(|&previous| m.overlaps(previous.into()))
            {
                return Err(Invalid::Overlap);
            }
        }
        Ok(Self {
            plan,
            granule,
            bits,
            phase: Phase::Installing,
            owned: 0,
            pending: None,
        })
    }
    /// Original immutable plan.
    pub const fn mappings(&self) -> &'a [E] {
        self.plan
    }
    /// Number of ranges requiring withdrawal or invalidation. This
    /// includes an unmap until its flush is confirmed.
    pub const fn owned(&self) -> usize {
        self.owned
    }
    /// Number of installed software entries. During a withdrawal this
    /// excludes the final unmapped range even though its storage remains
    /// owned until the invalidation finishes. See [`Self::owned`].
    pub const fn mapped(&self) -> usize {
        if matches!(self.phase, Phase::Retiring) {
            self.owned - 1
        } else {
            self.owned
        }
    }
    /// Whether an invalidation still has to complete.
    pub const fn pending(&self) -> bool {
        self.pending.is_some()
    }
    /// The pending record, if any, for channel-specific recovery.
    pub const fn flush(&self) -> Option<&F> {
        self.pending.as_ref()
    }
    /// Every mapping has been installed and is visible to DMA.
    pub const fn active(&self) -> bool {
        self.owned == self.plan.len() && !self.pending() && matches!(self.phase, Phase::Installing)
    }
    /// Expose an existing physical RAM buffer at its device address
    /// within one installed plan entry. No table edits or DMA accesses.
    /// Failure returns the buffer unchanged, including on a pending
    /// invalidation or a changed translation anywhere in its range.
    ///
    /// The original [`DmaBuffer::bus_addr`] must be a physical address.
    /// Supply the same domain used for activation. This verifies the
    /// geometry and translations of the intersected pages. The host
    /// must still ensure the device is attached to this domain, use
    /// only the granted directions, and stop all users of the returned
    /// buffer before [`Self::release`]. [`Remap::into_inner`] recovers
    /// the original address and ownership independently of the lease.
    pub fn remap<D: DmaBuffer>(
        &self,
        domain: &(impl Domain<Flush = F> + ?Sized),
        index: usize,
        buffer: D,
    ) -> Result<Remap<D>, D> {
        if !self.active() || !self.geometry(domain) {
            return Err(buffer);
        }
        let Some(&entry) = self.plan.get(index) else {
            return Err(buffer);
        };
        let mapping = entry.into();
        let pa = buffer.bus_addr().0;
        let bytes = buffer.len() as u64;
        let Some(address) = mapping.dma_address(pa, bytes) else {
            return Err(buffer);
        };
        let Ok(pages) = Mapping::cover(address.0, pa, bytes, mapping.prot, self.granule) else {
            return Err(buffer);
        };
        if !pages.matches(domain, self.granule) {
            return Err(buffer);
        }
        Remap::new(buffer, address)
    }
    /// All edits have been withdrawn and their flushes completed.
    pub const fn is_clear(&self) -> bool {
        self.owned == 0
    }
    fn geometry(&self, d: &(impl Domain + ?Sized)) -> bool {
        d.iova_bits() == self.bits && d.page_sizes().granule() == Some(self.granule)
    }
    async fn complete<D, I>(
        &mut self,
        h: &(impl Hal + ?Sized),
        d: &mut D,
        i: &mut I,
    ) -> Result<(), Error<D::Error, I::Error>>
    where
        D: Domain<Flush = F> + ?Sized,
        I: Invalidate<F> + ?Sized,
    {
        if self.pending.is_some() {
            inv::complete(h, d, i, &mut self.pending)
                .await
                .map_err(|e| Error::Invalidate(self.owned - 1, e))?;
            if self.phase == Phase::Retiring {
                self.owned -= 1;
                self.phase = Phase::Releasing;
            }
        }
        Ok(())
    }

    /// Install the remaining prefix in order. On failure or cancellation
    /// keep all backing pages reserved. Reconcile an interrupted hardware
    /// invalidation channel, then retry or call [`Self::release`].
    pub async fn activate<D, I>(
        &mut self,
        h: &(impl Hal + ?Sized),
        d: &mut D,
        i: &mut I,
    ) -> Result<(), Error<D::Error, I::Error>>
    where
        D: Domain<Flush = F> + ?Sized,
        I: Invalidate<F> + ?Sized,
    {
        if self.phase != Phase::Installing {
            return Err(Error::Releasing);
        }
        if !self.geometry(d) {
            return Err(Error::Geometry);
        }
        self.complete(h, d, i).await?;
        while let Some(&entry) = self.plan.get(self.owned) {
            let m = entry.into();
            self.pending = d
                .map(h, m.iova, m.pa, m.len, m.prot)
                .map_err(|e| Error::Map(self.owned, e))?;
            self.owned += 1;
            self.complete(h, d, i).await?;
        }
        Ok(())
    }

    /// Withdraw only successfully installed mappings in reverse order.
    /// Complete an earlier map flush first. Failed invalidations keep the
    /// range pinned, even when the page-table entry is already absent.
    /// After channel recovery repeat this operation until it succeeds.
    pub async fn release<D, I>(
        &mut self,
        h: &(impl Hal + ?Sized),
        d: &mut D,
        i: &mut I,
    ) -> Result<(), Error<D::Error, I::Error>>
    where
        D: Domain<Flush = F> + ?Sized,
        I: Invalidate<F> + ?Sized,
    {
        if self.is_clear() {
            return Ok(());
        }
        if !self.geometry(d) {
            return Err(Error::Geometry);
        }
        if self.phase == Phase::Installing {
            self.phase = Phase::Releasing;
        }
        self.complete(h, d, i).await?;
        while self.owned != 0 {
            let index = self.owned - 1;
            let m = self.plan[index].into();
            if !m.matches(d, self.granule) {
                return Err(Error::Ownership(index));
            }
            self.pending = Some(d.unmap(m.iova, m.len).map_err(|e| Error::Unmap(index, e))?);
            self.phase = Phase::Retiring;
            self.complete(h, d, i).await?;
        }
        self.phase = Phase::Installing;
        Ok(())
    }
}
