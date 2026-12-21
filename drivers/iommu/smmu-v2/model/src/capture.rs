//! Install the DMA view of a live v500 in another simulator.
use super::{Abort, FIRST, LOCK_BASE, Model, TBU_BASE, TCU_BASE};
use hw::{BusAddr, Mmio};
use iommu::{Access, Prot, lease::Mapping};
use sim::{DmaPages, Sim, SimMmio};
use smmu_v2::{Controller, Error, Fault, Query, Tbu};

/// Stream-specific cause of a failed page capture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WalkError {
    /// The TBU could not service the query.
    Driver(Error),
    /// The model's stream translation refused an allowed access.
    Device(Query, Abort),
    /// ECATS and device translation disagree.
    Address(Query),
    /// A read-only mapping accepted a device write.
    Writable(u64),
}

/// A mapping, TBU or device check failed. No partial snapshot is returned.
pub type CaptureError = iommu_model::CaptureError<WalkError>;

/// Capture an unprivileged data stream using a configured v500 TBU.
/// Checks the first and last byte of each 4 KiB page with hardware
/// ECATS, the model's device translation and the supplied physical
/// address. Also probes write denial on read-only pages. A write-only
/// entry exposes only writes to the routed device, even on translation
/// formats that imply read permission for writable pages.
///
/// Pass a live `lease.mappings()` after mapping and invalidation.
/// Install the returned snapshot on the master's `sim::Bus` and
/// quiesce the master and remove the snapshot before changing the
/// tables, permissions or stream. An empty slice yields a blocking route.
pub fn dma_pages(
    sim: &Sim<Model>,
    controller: &mut Controller<SimMmio<Model>>,
    sid: u16,
    mappings: &[Mapping],
) -> Result<DmaPages, CaptureError> {
    let mmio = sim.mmio();
    let mut tbu = Tbu::probe(
        mmio.window(TBU_BASE),
        mmio.window(LOCK_BASE),
        &mmio.window(TCU_BASE),
        FIRST,
        1024,
    )
    .map_err(|e| CaptureError::Walk(WalkError::Driver(e)))?;
    iommu_model::dma_pages(
        mappings,
        |m| Some(BusAddr(m.iova)),
        |m, _, iova, access| {
            let q = Query {
                sid,
                iova,
                access,
                privileged: false,
                instruction: false,
            };
            let ecats = sim
                .run(controller.ecats(sim, &mut tbu, q))
                .map_err(WalkError::Driver)?;
            let device = sim
                .with_device(|model, cx| model.translate(cx, q))
                .map_err(|e| WalkError::Device(q, e))?;
            if ecats != device {
                return Err(WalkError::Address(q));
            }
            if !m.prot.contains(Prot::WRITE) {
                let write = Query {
                    access: Access::Write,
                    ..q
                };
                match sim.run(controller.ecats(sim, &mut tbu, write)) {
                    Err(Error::Device(Fault::Translation(_))) => (),
                    Err(e) => return Err(WalkError::Driver(e)),
                    Ok(_) => return Err(WalkError::Writable(q.iova)),
                }
            }
            Ok(BusAddr(device))
        },
    )
}
