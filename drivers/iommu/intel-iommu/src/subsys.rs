//! The shared IOMMU contracts ([`iommu`]) over this driver's values.
//!
//! | Contract | Here |
//! |----------|------|
//! | [`iommu::Domain`] | [`Domain`]: `map`/`unmap` return the [`Flush`] they owe (`map`'s only under caching mode or `RWBF`); `flushed` has nothing to release (tables stay until `into_buffer`) |
//! | [`iommu::Invalidate`] | [`Controller`] (register-based invalidation) and [`Queued`] (a controller with its [`InvQueue`]: the write-buffer flush by register, the rest queued) |
//! | [`iommu::InvalidationQueue`] | [`InvQueue`]: sync `submit`/`poll`; a flush owing a write-buffer flush is refused, the queue has no descriptor for it |
//! | [`iommu::Attach`] | [`RootTable`] with any `Invalidate<Flush>`: write the context entry, apply its flush |
//! | [`iommu::Fault`] | `From<FaultRecord>` |

use core::task::Poll;

use hw::{Barrier, DmaBuffer, Hal, Mmio};
use iommu::{Prot, Reason};

use crate::ctrl::Controller;
use crate::domain::Domain;
use crate::error::{Error, Invalid, Result};
use crate::qi::{InvQueue, Ticket};
use crate::table::RootTable;
use crate::wire::caps::SourceId;
use crate::wire::fault::{Access, FaultRecord};
use crate::wire::inv::Flush;
use crate::wire::pte::{Perms, level_size};

/// Linux `vtdss_pt_iommu_set_prot()`: read and write become `R`/`W`; the
/// other `IOMMU_*` bits have no second-level meaning (snooping is a domain
/// property, `PT_FEAT_VTDSS_FORCE_COHERENCE`, not set by this driver).
#[inline]
#[must_use]
pub const fn perms_for(prot: Prot) -> Perms {
    let mut p = Perms::NONE;
    if prot.contains(Prot::READ) {
        p = p.with(Perms::READ);
    }
    if prot.contains(Prot::WRITE) {
        p = p.with(Perms::WRITE);
    }
    p
}

impl<D: DmaBuffer> iommu::Domain for Domain<D> {
    type Error = Error;
    type Flush = Flush;

    /// 4 KiB, and the large pages `CAP.SLLPS` offers below the top level
    /// (`hardware_largepage_caps()`; leaves never sit in the top table).
    fn page_sizes(&self) -> iommu::PageSizes {
        let large = self.unit().caps.large_pages();
        let top = self.agaw().levels();
        let mut s = iommu::PageSizes::SZ_4K;
        for level in 2..=3u8 {
            if large & (1 << (level - 2)) != 0 && level < top {
                s = s.with(iommu::PageSizes(level_size(level)));
            }
        }
        s
    }

    fn iova_bits(&self) -> u8 {
        self.width()
    }

    #[inline]
    fn map<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        iova: u64,
        pa: u64,
        len: u64,
        prot: Prot,
    ) -> Result<Option<Flush>> {
        let f = Domain::map(self, b, iova, pa, len, perms_for(prot))?;
        Ok(if f.is_none() { None } else { Some(f) })
    }

    #[inline]
    fn unmap(&mut self, iova: u64, len: u64) -> Result<Flush> {
        Domain::unmap(self, iova, len)
    }

    /// Nothing to release: cleared entries' tables stay for later maps.
    #[inline]
    fn flushed(&mut self, _flush: Flush) {}

    fn iova_to_phys(&self, iova: u64) -> Option<u64> {
        self.translate(iova).ok().flatten().map(|t| t.pa)
    }
}

/// Register-based invalidation ([`Controller::invalidate`]); refused while
/// queued invalidation is on.
impl<M: Mmio> iommu::Invalidate<Flush> for Controller<M> {
    type Error = Error;

    async fn invalidate<H: Hal + ?Sized>(&mut self, hal: &H, flush: &Flush) -> Result<()> {
        Controller::invalidate(self, hal, *flush).await
    }
}

/// A controller and its invalidation queue, for applying a whole [`Flush`]
/// with queued invalidation on: [`Controller::invalidate_queued`] (the
/// write-buffer flush is a `GCMD` write, which only the controller makes).
/// Borrowed for as long as the caller needs it
/// ([`Controller::queued`]).
pub struct Queued<'a, M, M2, D> {
    ctrl: &'a mut Controller<M>,
    queue: &'a mut InvQueue<M2, D>,
}

impl<M: Mmio> Controller<M> {
    /// Pair the controller with its invalidation queue as one
    /// [`iommu::Invalidate`].
    pub fn queued<'a, M2, D>(&'a mut self, queue: &'a mut InvQueue<M2, D>) -> Queued<'a, M, M2, D> {
        Queued { ctrl: self, queue }
    }
}

impl<M: Mmio, M2: Mmio, D: DmaBuffer> iommu::Invalidate<Flush> for Queued<'_, M, M2, D> {
    type Error = Error;

    async fn invalidate<H: Hal + ?Sized>(&mut self, hal: &H, flush: &Flush) -> Result<()> {
        self.ctrl.invalidate_queued(hal, self.queue, *flush).await
    }
}

/// The queue alone: context-cache and IOTLB invalidations. A flush that
/// owes a write-buffer flush is refused ([`Invalid::WriteBufferFlush`]):
/// use [`Queued`].
impl<M: Mmio, D: DmaBuffer> iommu::Invalidate<Flush> for InvQueue<M, D> {
    type Error = Error;

    async fn invalidate<H: Hal + ?Sized>(&mut self, hal: &H, flush: &Flush) -> Result<()> {
        queue_only(flush)?;
        InvQueue::invalidate(self, hal, *flush).await
    }
}

impl<M: Mmio, D: DmaBuffer> iommu::InvalidationQueue<Flush> for InvQueue<M, D> {
    type Ticket = Ticket;

    fn submit<B: Barrier + ?Sized>(&mut self, b: &B, flush: &Flush) -> Result<Ticket> {
        queue_only(flush)?;
        InvQueue::submit(self, b, flush)
    }

    fn poll<B: Barrier + ?Sized>(&mut self, b: &B, ticket: Ticket) -> Poll<Result<()>> {
        match InvQueue::poll(self, b, ticket) {
            Ok(true) => Poll::Ready(Ok(())),
            Ok(false) => Poll::Pending,
            Err(e) => Poll::Ready(Err(e)),
        }
    }
}

fn queue_only(flush: &Flush) -> Result<()> {
    if flush.write_buffer {
        return Err(Invalid::WriteBufferFlush.into());
    }
    Ok(())
}

/// Attach through the root table: write `dev`'s context entry pointing at
/// the domain ([`RootTable::attach`]), or clear it for detach (the unit
/// then blocks the device, Linux's blocking domain), and apply the
/// returned [`Flush`] through `Q`. Attaching a device that already has an
/// entry is refused ([`Invalid::Attached`]): detach it first.
impl<D, D2, Q> iommu::Attach<Domain<D2>, Q> for RootTable<D>
where
    D: DmaBuffer,
    D2: DmaBuffer,
    Q: iommu::Invalidate<Flush, Error = Error> + ?Sized,
{
    /// The requester's bus/device/function.
    type Device = SourceId;
    type Error = Error;

    async fn attach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut Q,
        sid: SourceId,
        dom: &Domain<D2>,
    ) -> Result<()> {
        let f = RootTable::attach(self, hal, dom.unit(), sid, dom.context_entry())?;
        if !f.is_none() {
            q.invalidate(hal, &f).await?;
        }
        Ok(())
    }

    async fn detach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut Q,
        sid: SourceId,
    ) -> Result<()> {
        let f = RootTable::detach(self, sid)?;
        if !f.is_none() {
            q.invalidate(hal, &f).await?;
        }
        Ok(())
    }
}

/// A primary fault record as the shared plain data (Linux
/// `dmar_fault_do_one()` → `report_iommu_fault()` for DMA remapping
/// reasons).
impl From<FaultRecord> for iommu::Fault {
    fn from(r: FaultRecord) -> Self {
        Self {
            device: u32::from(r.source.0),
            iova: r.addr,
            access: match r.access {
                Access::Read => iommu::Access::Read,
                Access::Write => iommu::Access::Write,
            },
            reason: reason(r.reason),
            pasid: r.pasid,
            code: r.reason,
        }
    }
}

/// The legacy DMA-remapping reasons (VT-d §7.2.3, Linux
/// `dma_remap_fault_reasons[]`), coarsely.
const fn reason(code: u8) -> Reason {
    match code {
        // "Access beyond MGAW"
        0x4 => Reason::Unmapped,
        // "PTE Write access is not set", "PTE Read access is not set"
        0x5 | 0x6 => Reason::Permission,
        // root/context entry clear or invalid, reserved bits in them,
        // "Blocked a DMA translation request"
        0x1..=0x3 | 0xa | 0xb | 0xd => Reason::Config,
        // "Next page table ptr is invalid", "Root table address
        // invalid", "Context table ptr is invalid"
        0x7..=0x9 => Reason::Fetch,
        _ => Reason::Other,
    }
}
