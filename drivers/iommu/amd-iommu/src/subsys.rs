//! The shared IOMMU contracts ([`iommu`]) over this driver's values.
//!
//! | Contract | Here |
//! |----------|------|
//! | [`iommu::Domain`] | [`Domain`]: `map` owes nothing unless the IOMMU caches not-present entries, `unmap` an `INVALIDATE_IOMMU_PAGES`; `flushed` has nothing to release (tables stay until `into_buffer`) |
//! | [`iommu::Invalidate`] | [`CmdBuffer`]: the flush's commands and a `COMPLETION_WAIT`, awaited |
//! | [`iommu::InvalidationQueue`] | [`CmdBuffer`]: sync `submit`/`poll` |
//! | [`iommu::Attach`] | [`DeviceTable`] with any `Invalidate<Flush>`: write the DTE, apply its flush; detach writes Linux's blocking entry |
//! | [`iommu::Fault`] | [`Event::fault`] for page faults and table errors |

use core::task::Poll;

use hw::{Barrier, DmaBuffer, Hal, Mmio};
use iommu::{Prot, Reason};

use crate::cmdbuf::{CmdBuffer, Ticket};
use crate::domain::Domain;
use crate::error::{Error, Result};
use crate::table::DeviceTable;
use crate::wire::event::{EVENT_FLAG_GN, EVENT_FLAG_PR, Event, EventKind};
use crate::wire::inv::Flush;
use crate::wire::pte::Perms;

/// Linux `amdv1pt_iommu_set_prot()`: read and write become `IR`/`IW`; the
/// other `IOMMU_*` bits have no v1 meaning (`FC` is set on every leaf).
#[inline]
#[must_use]
pub const fn perms_for(prot: Prot) -> Perms {
    Perms {
        read: prot.contains(Prot::READ),
        write: prot.contains(Prot::WRITE),
    }
}

impl<D: DmaBuffer> iommu::Domain for Domain<D> {
    type Error = Error;
    type Flush = Flush;

    fn page_sizes(&self) -> iommu::PageSizes {
        Domain::page_sizes(self)
    }

    fn iova_bits(&self) -> u8 {
        self.width() as u8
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
        Domain::map(self, b, iova, pa, len, perms_for(prot))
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

impl<M: Mmio, D: DmaBuffer> iommu::Invalidate<Flush> for CmdBuffer<M, D> {
    type Error = Error;

    async fn invalidate<H: Hal + ?Sized>(&mut self, hal: &H, flush: &Flush) -> Result<()> {
        CmdBuffer::invalidate(self, hal, flush).await
    }
}

impl<M: Mmio, D: DmaBuffer> iommu::InvalidationQueue<Flush> for CmdBuffer<M, D> {
    type Ticket = Ticket;

    fn submit<B: Barrier + ?Sized>(&mut self, b: &B, flush: &Flush) -> Result<Ticket> {
        CmdBuffer::submit(self, b, flush)
    }

    fn poll<B: Barrier + ?Sized>(&mut self, b: &B, ticket: Ticket) -> Poll<Result<()>> {
        match CmdBuffer::poll(self, b, ticket) {
            Ok(true) => Poll::Ready(Ok(())),
            Ok(false) => Poll::Pending,
            Err(e) => Poll::Ready(Err(e)),
        }
    }
}

/// Attach through the device table: write `dev`'s DTE translating through
/// the domain's table, or Linux's blocking entry for detach, and apply the
/// returned [`Flush`] through `Q`.
impl<D, D2, Q> iommu::Attach<Domain<D2>, Q> for DeviceTable<D>
where
    D: DmaBuffer,
    D2: DmaBuffer,
    Q: iommu::Invalidate<Flush, Error = Error> + ?Sized,
{
    /// The requester id.
    type Device = u16;
    type Error = Error;

    async fn attach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut Q,
        devid: u16,
        dom: &Domain<D2>,
    ) -> Result<()> {
        let f = DeviceTable::attach(self, hal, devid, dom.domid(), dom.mode(), dom.root())?;
        q.invalidate(hal, &f).await
    }

    async fn detach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut Q,
        devid: u16,
    ) -> Result<()> {
        let f = DeviceTable::detach(self, hal, devid)?;
        q.invalidate(hal, &f).await
    }
}

impl Event {
    /// The event as the shared plain data, for the kinds Linux reports as
    /// faults (`amd_iommu_report_page_fault()` → `report_iommu_fault()`)
    /// and the table errors an embedder acts on the same way. `None` for
    /// command and log events.
    #[must_use]
    pub fn fault(&self) -> Option<iommu::Fault> {
        let reason = match self.kind {
            EventKind::IoPageFault => {
                if self.flags & EVENT_FLAG_PR != 0 {
                    Reason::Permission
                } else {
                    Reason::Unmapped
                }
            }
            EventKind::IllegalDevTableEntry | EventKind::InvalidDeviceRequest => Reason::Config,
            EventKind::DevTabHardwareError | EventKind::PageTabHardwareError => Reason::Fetch,
            _ => return None,
        };
        Some(iommu::Fault {
            device: u32::from(self.devid),
            iova: self.address,
            access: if self.is_write() {
                iommu::Access::Write
            } else {
                iommu::Access::Read
            },
            reason,
            pasid: (self.flags & EVENT_FLAG_GN != 0).then_some(self.pasid),
            code: self.kind.raw(),
        })
    }
}
