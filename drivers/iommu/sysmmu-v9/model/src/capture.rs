//! Check DMA destinations through an optional upstream aperture and
//! the programmed translation tables.
use super::{Abort, Model, Request};
use hw::BusAddr;
use iommu::lease::Mapping;
use iommu_model::CaptureError;
use sim::{Ctx, DmaPages, Sim};
use sysmmu_v9::regs::{CTRL_VM, vm};

/// One device-side page walk could not be completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WalkError {
    /// The stream was removed, disabled, bypassed or out of range.
    Inactive,
    /// Missing or unexpected intermediate address.
    Aperture(BusAddr),
    /// Page walk or access failure.
    Translation(Abort),
}

impl Model {
    // Bypass can be valid for stand-alone transactions. It must never
    // make an identity-mapped capture look like a successful page walk.
    pub(super) fn checked(&mut self, cx: &Ctx, q: Request) -> Result<BusAddr, WalkError> {
        if !self.presence.is_present()
            || q.vid >= self.cfg.vms.min(8)
            || self.reg(vm(CTRL_VM, q.vid).offset) & 1 == 0
        {
            return Err(WalkError::Inactive);
        }
        self.translate(cx, q)
            .map(BusAddr)
            .map_err(WalkError::Translation)
    }
}

/// Capture a permission-specific RAM snapshot after domain installation
/// and invalidation. For each lease entry, `device_base` gives the
/// address visible to the DMA master. `aperture` translates its requests
/// to expected IOVAs, for example through a PCIe inbound window.
/// For a direct master pass `|m| Some(BusAddr(m.iova))` and `|a| Some(a.0)`.
///
/// Uses the VM, PMMU, SID and transaction identifiers in `stream`.
/// The walker supplies address and direction per page. A failed walk
/// may latch a transaction fault. Use the returned snapshot only while
/// stream state, permissions, mappings and upstream routing are unchanged.
pub fn dma_pages(
    sim: &Sim<Model>,
    stream: Request,
    mappings: &[Mapping],
    device_base: impl FnMut(Mapping) -> Option<BusAddr>,
    mut aperture: impl FnMut(BusAddr) -> Option<u64>,
) -> Result<DmaPages, CaptureError<WalkError>> {
    iommu_model::dma_pages(mappings, device_base, |_, device, iova, access| {
        if iova >= 1 << 36 || aperture(device) != Some(iova) {
            return Err(WalkError::Aperture(device));
        }
        sim.with_device(|model, cx| {
            model.checked(
                cx,
                Request {
                    address: iova,
                    access,
                    ..stream
                },
            )
        })
    })
}
