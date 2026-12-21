//! Exclusive handoff of an isochronous ring to a second DMA master.
use super::{BusAddr, Command, DeviceHandle, TransferError, XSpeed, XhciHost, xerr};
use crate::wire::context::EpState;
use hw::{Barrier, DmaBuffer, Fence, Hal, Mmio};

/// Empty isochronous ring in the controller's native speed encoding.
pub type SharedRing = usb::host::IsochRing<XSpeed>;

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    XhciHost<M, D, SLOTS, EPS, Q>
{
    /// Controller-visible address of the device context base address array.
    #[must_use]
    pub fn dcbaa_addr(&self) -> BusAddr {
        self.dcbaa.bus_addr()
    }

    pub(super) fn require_owner(&self, i: usize) -> Result<(), TransferError> {
        if self.slots[i].eps.iter().any(|e| e.lent) {
            Err(TransferError::Busy)
        } else {
            Ok(())
        }
    }

    /// Lend a configured, empty isochronous ring starting at its first
    /// TRB. Reject host submission, reconfiguration, reset, teardown and
    /// suspend while the remote owns it. Arrange an independent event
    /// consumer, e.g. [`crate::Secondary`], and route remote TRBs there.
    /// linux: `xhci_get_xfer_ring_phys_addr` and `setup_transfer_ring`.
    pub fn lend_isoch(
        &mut self,
        h: &(impl Barrier + ?Sized),
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<SharedRing, TransferError> {
        let i = self.slot_index(dev)?;
        let e = self
            .endpoint_index(i, endpoint)?
            .ok_or(TransferError::Unsupported)?;
        let slot = &mut self.slots[i];
        let ep = &mut slot.eps[e];
        if !ep.isoch {
            return Err(TransferError::Unsupported);
        }
        let transfer = &slot.rings[e];
        let ring = transfer.ring();
        if ep.halted.is_some()
            || transfer.in_flight() != 0
            || ring.index().enqueue() != 0
            || ring.index().dequeue() != 0
            || self.inbox.queue[..self.inbox.queued]
                .iter()
                .flatten()
                .any(|c| c.device == dev && c.endpoint == endpoint)
        {
            return Err(TransferError::Busy);
        }
        ring.buffer().sync_for_device(0, ring.buffer().len());
        h.fence(Fence::DmaWrite);
        ep.lent = true;
        Ok(SharedRing {
            slot: dev.0,
            endpoint,
            dci: ep.dci,
            speed: slot.speed,
            first: ring.addr_of(0),
            segments: ring.index().segments(),
            per_segment: ring.index().per_segment(),
            cycle: ring.cycle(),
            free: ring.free(),
            max_packet: ep.max_packet & 0x7ff,
        })
    }

    /// Reclaim a ring after the remote producer has quiesced. Stop (or
    /// reset) the endpoint and establish a fresh TR dequeue pointer.
    /// On failure keep the memory pinned and retry or reset the host.
    /// linux: `xhci_stop_endpoint`, `xhci_set_tr_dequeue`.
    pub async fn reclaim_isoch<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<(), TransferError> {
        let i = self.slot_index(dev)?;
        let e = self.slots[i]
            .eps
            .iter()
            .position(|e| e.lent && e.address == endpoint)
            .ok_or(TransferError::Unsupported)?;
        let dci = self.slots[i].eps[e].dci;
        let timeout = self.ctrl.timeouts().command.limit;
        if self.slots[i].out.endpoint(dci).ep_state == EpState::Halted {
            self.command(
                h,
                Command::ResetEndpoint {
                    slot_id: dev.0,
                    ep_id: dci,
                    transfer_state_preserve: false,
                },
            )
            .await
            .map_err(|e| xerr(e, timeout))?;
        } else {
            self.stop_endpoint(h, dev.0, dci, timeout).await?;
        }
        let ring = &mut self.slots[i].rings[e];
        let buf = ring.buffer_mut();
        buf.sync_for_cpu(0, buf.len());
        h.fence(Fence::DmaRead);
        ring.reset();
        let (addr, dcs) = ring.dequeue_pointer();
        self.command(
            h,
            Command::SetTrDequeuePointer {
                slot_id: dev.0,
                ep_id: dci,
                stream_id: 0,
                pointer: addr.0,
                dcs,
                sct: 0,
            },
        )
        .await
        .map_err(|e| xerr(e, timeout))?;
        self.slots[i].eps[e].lent = false;
        Ok(())
    }
}
impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    usb::host::IsochOffload for XhciHost<M, D, SLOTS, EPS, Q>
{
    type Speed = XSpeed;
    fn dcbaa_addr(&self) -> BusAddr {
        Self::dcbaa_addr(self)
    }
    fn lend_isoch(
        &mut self,
        h: &(impl Barrier + ?Sized),
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<SharedRing, TransferError> {
        Self::lend_isoch(self, h, dev, endpoint)
    }
    fn reclaim_isoch<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> impl Future<Output = Result<(), TransferError>> {
        Self::reclaim_isoch(self, h, dev, endpoint)
    }
}
