//! Fixed context-bank mappings for the IPA and trusted peers.
//!
//! linux: ipa_smmu_ap_cb_probe, ipa_smmu_wlan_cb_probe,
//! ipa3_iommu_map, ipa3_smmu_map_peer_reg, ipa3_smmu_map_peer_buff.
//! The AP filter item and integrated memory use identity mappings.
//! The caller selects each stream and attaches its translated domain.
//!
//! Obtain authorization for **all** pages in every returned mapping.
//! This includes bytes preceding or following the requested range. The
//! caller reserves the pages and IOVAs through successful lease release,
//! serializes invalidations and quiesces both sides before withdrawal.
//! This module never changes stream assignment or security policy.

use hw::{BusAddr, DmaBuffer, Hal, Mmio, Segment};
use iommu::{
    Domain, Prot,
    lease::{Invalid, Lease, Mapping},
};
use qcom_smem::{Controller, Item, Target};

/// SMEM_IPA_FILTER_TABLE in the modem-facing SMEM partition.
pub const FILTER_TABLE: u16 = 497;
/// Downstream fallback if firmware supplies no size. Explicit sizes
/// must agree with the modem and any existing allocation.
pub const FILTER_BYTES: u32 = 8 * 1024;

/// A verified shared filter table. Valid only in this SMEM generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filters {
    item: Item,
    region: u64,
}
impl Filters {
    /// Obtain the firmware allocation, reusing without clearing. A
    /// cancelled operation can be retried with the same parameters.
    pub async fn ensure<M: Mmio, D: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        smem: &mut Controller<M, D>,
        target: Target,
        bytes: u32,
    ) -> qcom_smem::Result<Self> {
        let item = smem.ensure(h, target, FILTER_TABLE, bytes as usize).await?;
        if item.len() != bytes as usize || item.is_empty() {
            return Err(qcom_smem::Fault::Size.into());
        }
        Ok(Self {
            item,
            region: smem.memory()?.len() as u64,
        })
    }
    /// Validated payload. Its bus address need not be physical.
    pub const fn item(self) -> Item {
        self.item
    }
}

/// Which IPA stream domain owns these mappings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Context {
    /// Application processor and its GSI channels.
    Ap,
    /// IPA firmware microcontroller.
    Uc,
    /// Wi-Fi peer.
    Wlan,
    /// Dedicated 60 GHz peer.
    Wigig,
}
/// Maximum DMA address width accepted by the IPA attachment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Width {
    /// Downstream 32-bit DMA mask.
    Bits32,
    /// Wide DMA mask, still limited by the supplied domain.
    Wide,
}
/// IOVAs already managed by the host's streaming DMA allocator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pool {
    /// First reserved byte.
    pub start: u64,
    /// Size in bytes.
    pub bytes: u64,
}
/// Contiguous physical backing for a slice of a peer buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Physical {
    /// Physical address of the first byte.
    pub start: u64,
    /// Number of actual payload bytes.
    pub bytes: u32,
}
/// Requested device-visible segment and the whole pages it consumes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    segment: Segment,
    mapping: Mapping,
}
impl Entry {
    /// Unused scratch. Exclude it from a submitted plan.
    pub const EMPTY: Self = Self {
        segment: Segment::new(BusAddr(0), 0),
        mapping: Mapping::EMPTY,
    };
    /// Exact DMA payload, excluding any page padding.
    pub const fn segment(self) -> Segment {
        self.segment
    }
    /// Whole pages the embedding must reserve before activation.
    pub const fn mapping(self) -> Mapping {
        self.mapping
    }
}
impl From<Entry> for Mapping {
    fn from(entry: Entry) -> Self {
        entry.mapping
    }
}

/// Fixed translation rules for a single already-attached domain.
#[derive(Clone, Copy, Debug)]
pub struct Bank {
    context: Context,
    pool: Option<Pool>,
    bits: u8,
    granule: u64,
    coherent: bool,
}
impl Bank {
    /// Bind the active domain geometry and reserved streaming area.
    /// AP and microcontroller mappings must be disjoint from the entire
    /// streaming pool. WLAN clients own their allocator separately.
    pub fn new(
        d: &(impl Domain + ?Sized),
        context: Context,
        width: Width,
        coherent: bool,
        pool: Option<Pool>,
    ) -> Result<Self, Invalid> {
        let granule = d.page_sizes().granule().ok_or(Invalid::Geometry)?;
        let bits = d.iova_bits();
        if !(1..=64).contains(&bits) {
            return Err(Invalid::Geometry);
        }
        let bits = if width == Width::Bits32 {
            bits.min(32)
        } else {
            bits
        };
        if let Some(p) = pool {
            let end = p.start.checked_add(p.bytes).ok_or(Invalid::Range)?;
            if p.bytes == 0 || bits < 64 && end > 1u64 << bits {
                return Err(Invalid::Range);
            }
        }
        Ok(Self {
            context,
            pool,
            bits,
            granule,
            coherent,
        })
    }
    /// Check an already constructed page mapping, including the entire
    /// rounded end, against the IPA aperture. Preserves caller-selected
    /// permissions, e.g. write-only event doorbells.
    pub fn check(self, m: Mapping) -> Result<(), Invalid> {
        m.check(self.granule, self.bits)?;
        if let Some(p) = self.pool
            && matches!(self.context, Context::Ap | Context::Uc)
            && m.overlaps(Mapping {
                iova: p.start,
                len: p.bytes,
                ..Mapping::EMPTY
            })
        {
            return Err(Invalid::Overlap);
        }
        Ok(())
    }
    fn entry(self, iova: u64, p: Physical, mmio: bool) -> Result<Entry, Invalid> {
        let mut prot = Prot::RW | Prot::NOEXEC;
        if mmio {
            prot |= Prot::MMIO;
        } else if self.coherent {
            prot |= Prot::CACHE;
        }
        let mapping = Mapping::cover(iova, p.start, u64::from(p.bytes), prot, self.granule)?;
        self.check(mapping)?;
        Ok(Entry {
            segment: Segment::new(BusAddr(iova), p.bytes),
            mapping,
        })
    }
    /// Platform-defined AP or WLAN additional mapping. Both addresses
    /// and the last byte must fit the ABI's 32-bit fields.
    pub fn additional(self, iova: u32, pa: u32, bytes: u32) -> Result<Entry, Invalid> {
        if !matches!(self.context, Context::Ap | Context::Wlan) {
            return Err(Invalid::Geometry);
        }
        let p = Physical {
            start: u64::from(pa),
            bytes,
        };
        let e = self.entry(u64::from(iova), p, true)?;
        if e.mapping.pa + e.mapping.len > 1 << 32 || e.mapping.iova + e.mapping.len > 1 << 32 {
            return Err(Invalid::Range);
        }
        Ok(e)
    }
    /// AP's integrated SRAM allocation. Supply its physical start.
    pub fn imem(self, p: Physical) -> Result<Entry, Invalid> {
        if self.context != Context::Ap {
            return Err(Invalid::Geometry);
        }
        self.entry(p.start, p, false)
    }
    /// Identity-map the filter item. Supply the corresponding physical
    /// base of the complete contiguous SMEM region, even if the host
    /// accesses SMEM via a different bus address. Refuse rounded pages
    /// extending outside that region.
    pub fn filters(self, smem_phys: u64, filters: Filters) -> Result<Entry, Invalid> {
        let end = smem_phys
            .checked_add(filters.region)
            .ok_or(Invalid::Range)?;
        let start = smem_phys
            .checked_add(filters.item.offset() as u64)
            .ok_or(Invalid::Range)?;
        let entry = self.imem(Physical {
            start,
            bytes: filters.item.len() as u32,
        })?;
        if entry.mapping.pa < smem_phys || entry.mapping.pa + entry.mapping.len > end {
            return Err(Invalid::Range);
        }
        Ok(entry)
    }
    /// Peer register window, including doorbells. Device memory remains
    /// non-cacheable on a coherent attachment. Use identical addresses
    /// for direct IPA client register mappings.
    pub fn registers(self, iova: u64, p: Physical) -> Result<Entry, Invalid> {
        self.entry(iova, p, true)
    }
    /// Peer buffer with contiguous physical backing.
    pub fn peer(self, iova: u64, p: Physical) -> Result<Entry, Invalid> {
        self.entry(iova, p, false)
    }
    /// Build a single contiguous IOVA from a physical scatterlist.
    /// Only the outermost ends may contain sub-page offsets. This
    /// prevents exposing padding between adjacent payloads. Output is
    /// scratch until success. Check for aliasing with other entries in
    /// [Self::lease] before activation.
    pub fn scatter<'a>(
        self,
        mut iova: u64,
        parts: &[Physical],
        out: &'a mut [Entry],
    ) -> Result<&'a [Entry], Invalid> {
        if parts.is_empty() {
            return Err(Invalid::Empty);
        }
        let out = out.get_mut(..parts.len()).ok_or(Invalid::Range)?;
        for (i, (&p, e)) in parts.iter().zip(out.iter_mut()).enumerate() {
            if i > 0 && !iova.is_multiple_of(self.granule) {
                return Err(Invalid::Alignment);
            }
            *e = self.peer(iova, p)?;
            iova = iova.checked_add(u64::from(p.bytes)).ok_or(Invalid::Range)?;
        }
        Ok(out)
    }
    /// Validate the full plan and borrow it as a persistent owner.
    /// Accepts both [Entry] and peer-provided [Mapping] records.
    /// Call [Lease::activate] before advertising any address. Retain
    /// the lease on cancellation or errors. After confirmed quiescence,
    /// [Lease::release] reverses even an interrupted acquisition.
    pub fn lease<'a, D: Domain + ?Sized, E: Copy + Into<Mapping>>(
        self,
        d: &D,
        entries: &'a [E],
    ) -> Result<Lease<'a, D::Flush, E>, Invalid> {
        if d.page_sizes().granule() != Some(self.granule) || d.iova_bits() < self.bits {
            return Err(Invalid::Geometry);
        }
        for &entry in entries {
            self.check(entry.into())?;
        }
        Lease::from_entries(d, entries)
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn aperture() {
        let p = Pool {
            start: u64::from(kani::any::<u32>()),
            bytes: u64::from(kani::any::<u32>()),
        };
        let bank = Bank {
            context: if kani::any() {
                Context::Ap
            } else {
                Context::Uc
            },
            bits: 32,
            granule: 4096,
            coherent: false,
            pool: Some(p),
        };
        let m = Mapping {
            iova: kani::any(),
            pa: 0,
            len: kani::any(),
            prot: Prot::RW,
        };
        if p.bytes > 0 && bank.check(m).is_ok() {
            assert!(m.iova + m.len <= 1 << 32);
            assert!(m.iova + m.len <= p.start || p.start + p.bytes <= m.iova);
        }
    }
    #[kani::proof]
    fn additional() {
        let iova = kani::any();
        let pa = kani::any();
        let bytes = kani::any();
        let bank = Bank {
            context: Context::Ap,
            bits: 40,
            granule: 4096,
            coherent: true,
            pool: None,
        };
        if let Ok(e) = bank.additional(iova, pa, bytes) {
            let m = e.mapping;
            assert!(m.prot.contains(Prot::RW | Prot::MMIO | Prot::NOEXEC));
            assert!(!m.prot.contains(Prot::CACHE));
            assert_eq!(u64::from(iova) - m.iova, u64::from(pa) - m.pa);
            assert!(m.len - (u64::from(iova) - m.iova) >= u64::from(bytes));
            assert!(u64::from(pa) + u64::from(bytes) <= 1 << 32);
        }
    }
}
