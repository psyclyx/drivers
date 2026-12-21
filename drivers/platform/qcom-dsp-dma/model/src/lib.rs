//! DSP data port over the software IOMMU's device view.
#![forbid(unsafe_code)]
#[cfg(feature = "v500")]
pub mod v500;
use core::ops::Range;
use hw::BusAddr;
use iommu::{Access, Domain};
pub use iommu_model::{Channel, Space};
use qcom_dsp_dma::Window;
use sim::Bus;
/// A peer in one SMMU context. Uses the current device view so stale
/// translations are observable while invalidation is pending.
pub struct Model {
    tag: u32,
}
impl Model {
    /// Match the context selected by the configuration.
    pub const fn new(window: Window) -> Self {
        Self { tag: window.tag() }
    }
    fn translate(
        &self,
        d: &Space,
        address: BusAddr,
        len: usize,
        access: Access,
    ) -> Option<Vec<(BusAddr, Range<usize>)>> {
        let low = address.0 & 0xffff_ffff;
        if address.0 >> 32 != u64::from(self.tag) || len == 0 || len as u64 > (1u64 << 32) - low {
            return None;
        }
        let granule = d.page_sizes().granule()?;
        let mut parts = vec![];
        let mut off = 0;
        while off < len {
            let iova = low + off as u64;
            let pa = d.translate(iova, access)?;
            let n = (granule - iova % granule).min((len - off) as u64) as usize;
            parts.push((BusAddr(pa), off..off + n));
            off += n;
        }
        Some(parts)
    }
    /// Read a complete tagged DSP range. Return false on translation
    /// failure or permission denial, leaving the destination untouched.
    pub fn read(&self, space: &Space, bus: &Bus, address: BusAddr, out: &mut [u8]) -> bool {
        let Some(parts) = self.translate(space, address, out.len(), Access::Read) else {
            return false;
        };
        for (pa, r) in parts {
            bus.read(pa, &mut out[r]);
        }
        true
    }
    /// Write a complete tagged DSP range, with the same checks as read.
    pub fn write(&self, space: &Space, bus: &mut Bus, address: BusAddr, data: &[u8]) -> bool {
        let Some(parts) = self.translate(space, address, data.len(), Access::Write) else {
            return false;
        };
        for (pa, r) in parts {
            bus.write(pa, &data[r]);
        }
        true
    }
}
