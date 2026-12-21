//! WDI2 translations between the WLAN and IPA I/O address spaces.
//!
//! Linux `icnss_smmu_map` rounds physical doorbells out to full pages.
//! `ol_txrx_ipa_uc_get_resource` shares the ring and packet storage.
//! The host owns all reservations, page backing, coherence and routing.

use super::{Aliases, CE_DOORBELL, Doorbells, Offload};
use crate::{Invalid, Result, ce, error::MEMORY};
use hw::{BusAddr, DmaBuffer, Segment};
use iommu::{Domain, Prot, lease::Mapping};

const DEVICE: Prot = Prot::WRITE.with(Prot::MMIO).with(Prot::NOEXEC);

/// Two GSI transfer words as seen from WLAN and the complete page
/// translations required to reach them. The words can share one page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DoorbellPlan {
    bells: Doorbells,
    plan: [Mapping; 2],
    len: usize,
}
impl DoorbellPlan {
    /// Reserve one or two pages from the beginning of a host-owned
    /// WLAN aperture. Pass the physical GSI transfer word addresses.
    /// Both registers must be distinct and naturally aligned. The host
    /// grants access to every byte in each selected register page.
    pub fn new(wlan: &(impl Domain + ?Sized), window: Segment, native: Doorbells) -> Result<Self> {
        let page = wlan.page_sizes().granule().ok_or(MEMORY)?;
        let plan = Self::build(page, window, native)?;
        for m in plan.mappings() {
            m.validate(wlan).map_err(|_| MEMORY)?;
        }
        Ok(plan)
    }
    fn build(page: u64, window: Segment, native: Doorbells) -> Result<Self> {
        if page < 4
            || !page.is_power_of_two()
            || !window.addr.is_aligned(page)
            || !ce::valid_range(window.addr, window.len as usize)
            || native.tx == native.rx
        {
            return Err(MEMORY);
        }
        let mut plan = [Mapping::EMPTY; 2];
        let mut len = 0;
        let mut word = |phys: BusAddr| -> Result<BusAddr> {
            if phys.0 == 0 || !phys.is_aligned(4) {
                return Err(MEMORY);
            }
            let base = phys.0 & !(page - 1);
            let offset = phys.0 - base;
            if len != 0 && plan[0].pa == base {
                return Ok(BusAddr(plan[0].iova + offset));
            }
            let iova = window.addr.0 + len as u64 * page;
            if iova.checked_add(page).is_none_or(|end| end > window.end()) {
                return Err(MEMORY);
            }
            let m = Mapping::cover(iova + offset, phys.0, 4, DEVICE, page).map_err(|_| MEMORY)?;
            plan[len] = m;
            len += 1;
            Ok(BusAddr(iova + offset))
        };
        let bells = Doorbells {
            tx: word(native.tx)?,
            rx: word(native.rx)?,
        };
        if bells.tx.0 == 0 || bells.rx.0 == 0 {
            return Err(MEMORY);
        }
        Ok(Self { bells, plan, len })
    }
    /// Supply these mappings to [`iommu::lease::Lease`] for the WLAN domain.
    pub fn mappings(&self) -> &[Mapping] {
        &self.plan[..self.len]
    }
    /// Use only after the entire lease is active.
    pub const fn bells(&self) -> Doorbells {
        self.bells
    }
}

/// IPA-side addressing. Packet pools retain the original IOVAs.
/// The caller can relocate each ring and the index page independently.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IpaMapping {
    /// Target addresses in the accelerator's domain.
    pub aliases: Aliases,
    /// Physical base of the WMAC register window. The CE5 producer
    /// register offset is added by the planner.
    pub registers: BusAddr,
    /// Use only for a cache-coherent path to shared DRAM.
    pub coherent: bool,
}

struct Plan<'a, 'b, D: ?Sized> {
    domain: &'a D,
    page: u64,
    storage: &'b mut [Mapping],
    count: usize,
}
impl<D: Domain + ?Sized> Plan<'_, '_, D> {
    fn push(&mut self, m: Mapping) -> Result<()> {
        m.validate(self.domain).map_err(|_| MEMORY)?;
        let used = &mut self.storage[..self.count];
        if used
            .iter()
            .any(|old| old.overlaps(m) || (old.pa < m.pa + m.len && m.pa < old.pa + old.len))
        {
            return Err(MEMORY);
        }
        if let Some(last) = used.last_mut()
            && last.prot == m.prot
            && last.iova + last.len == m.iova
            && last.pa + last.len == m.pa
        {
            last.len += m.len;
            return Ok(());
        }
        *self.storage.get_mut(self.count).ok_or(Invalid::Space)? = m;
        self.count += 1;
        Ok(())
    }
    fn mirror(
        &mut self,
        source: &(impl Domain + ?Sized),
        local: Segment,
        alias: BusAddr,
        rights: Prot,
    ) -> Result<()> {
        // Temporary mapping between two IOVAs for aligned iteration.
        // Translate each source page separately before committing a run.
        let span = Mapping::cover(
            alias.0,
            local.addr.0,
            u64::from(local.len),
            rights,
            self.page,
        )
        .map_err(|_| MEMORY)?;
        let mut offset = 0;
        while offset < span.len {
            let pa = source.iova_to_phys(span.pa + offset).ok_or(MEMORY)?;
            self.push(Mapping {
                iova: span.iova + offset,
                pa,
                len: self.page,
                prot: rights,
            })?;
            offset += self.page;
        }
        Ok(())
    }
}

impl<D: DmaBuffer> Offload<D> {
    /// Build IPA translations from installed WLAN mappings without
    /// editing either domain. The WLAN granule must be at least as large
    /// as the IPA granule. Use disjoint, exclusively reserved pages in
    /// both the target domain and physical memory. The host must
    /// authorize the full rounded-up
    /// extents and the CE5 register page, including neighboring bytes.
    ///
    /// Use at least eight slots for physically contiguous resources.
    /// Fragmented backing can require one per IPA page. On failure
    /// discard the scratch contents. Activate the returned plan via
    /// [`iommu::lease::Lease`] before connecting either GSI channel.
    /// Keep the source, destination and native doorbell pages pinned
    /// until all users have quiesced or been isolated.
    pub fn ipa_plan<'a>(
        &self,
        wlan: &(impl Domain + ?Sized),
        ipa: &(impl Domain + ?Sized),
        map: IpaMapping,
        storage: &'a mut [Mapping],
    ) -> Result<&'a [Mapping]> {
        let page = ipa.page_sizes().granule().ok_or(MEMORY)?;
        if page < 4 || wlan.page_sizes().granule().is_none_or(|src| src < page) {
            return Err(MEMORY);
        }
        let a = map.aliases;
        let r = self.areas;
        r.peers(a, 0)?;
        let mut plan = Plan {
            domain: ipa,
            page,
            storage,
            count: 0,
        };
        let base = if map.coherent {
            Prot::CACHE | Prot::NOEXEC
        } else {
            Prot::NOEXEC
        };
        // IPA consumes free buffers and ready RX frames, fills TX
        // descriptors and payloads, and publishes recycled RX pointers.
        for (local, alias, p) in [
            (r.tx, a.tx, Prot::READ),
            (r.ce, a.ce, Prot::RW),
            (r.rx, a.rx, Prot::READ),
            (r.returns, a.returns, Prot::WRITE),
            (r.indices, a.indices, Prot::RW),
            (r.pool, r.pool.addr, Prot::RW),
            (r.receive, r.receive.addr, Prot::READ),
        ] {
            plan.mirror(wlan, local, alias, base | p)?;
        }
        let reg = map
            .registers
            .0
            .checked_add(CE_DOORBELL as u64)
            .ok_or(MEMORY)?;
        let bell = Mapping::cover(a.ce_doorbell.0, reg, 4, DEVICE, page).map_err(|_| MEMORY)?;
        plan.push(bell)?;
        Ok(&plan.storage[..plan.count])
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(3)]
fn translated_gsi_words() {
    let native = Doorbells {
        tx: BusAddr(kani::any()),
        rx: BusAddr(kani::any()),
    };
    let window = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok(p) = DoorbellPlan::build(4096, window, native) {
        let same = native.tx.0 >> 12 == native.rx.0 >> 12;
        assert_eq!(p.len, if same { 1 } else { 2 });
        assert_ne!(p.bells.tx, p.bells.rx);
        for (word, phys) in [(p.bells.tx, native.tx), (p.bells.rx, native.rx)] {
            assert!(word.0 >= window.addr.0 && word.0 + 4 <= window.end());
            assert!(word.0 > 0 && word.is_aligned(4));
            assert!(ce::valid_range(word, 4));
            let m = p.plan[((word.0 - window.addr.0) >> 12) as usize];
            assert_eq!(m.pa + (word.0 - m.iova), phys.0);
            assert_eq!(m.prot, DEVICE);
        }
    }
}
