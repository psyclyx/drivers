//! Synchronize a device-side CLEAR_FEATURE with the controller's data
//! toggle or sequence number when there was no hardware stall.
use super::{Command, SetupPacket, TransferError, XhciHost, xerr};
use core::time::Duration;
use hw::{DmaBuffer, Hal, Mmio};

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    XhciHost<M, D, SLOTS, EPS, Q>
{
    // linux: xhci_endpoint_reset(). Stop before changing the toggle
    // only on an empty bulk or interrupt endpoint. Check before EP0
    // can send CLEAR_FEATURE, since the peer changes state immediately.
    pub(super) fn toggle_target(
        &self,
        i: usize,
        setup: SetupPacket,
    ) -> Result<Option<(usize, bool)>, TransferError> {
        let address = setup.index as u8;
        if setup != SetupPacket::clear_endpoint_halt(address) {
            return Ok(None);
        }
        let Some(e) = self.endpoint_index(i, address)? else {
            return Ok(None);
        };
        let slot = &self.slots[i];
        let ep = slot.eps[e];
        if ep.isoch || ep.halted.is_some() {
            // A hard Reset Endpoint clears the toggle itself.
            return Ok(None);
        }
        if (0..=ep.streams)
            .filter_map(|s| ep.ring_for(e, s))
            .any(|k| slot.rings[k].in_flight() != 0)
        {
            return Err(TransferError::Busy);
        }
        Ok(Some((e, ep.toggle_pending)))
    }

    pub(super) async fn reset_toggle<H: Hal>(
        &mut self,
        h: &H,
        i: usize,
        e: usize,
        timeout: Duration,
    ) -> Result<(), TransferError> {
        let id = self.slots[i].id;
        let dci = self.slots[i].eps[e].dci;
        self.stop_endpoint(h, id, dci, timeout).await?;
        let s = &mut self.slots[i];
        // Stop Endpoint updates the dequeue pointer in the output
        // context. Drop and add this DCI in one Configure Endpoint.
        let current = s.out.endpoint(dci);
        s.input.clear_endpoints();
        s.input
            .prepare_configure(&s.out.slot(), &[(dci, current)], 1 << dci);
        let cmd = Command::ConfigureEndpoint {
            input_context: s.input.bus_addr().0,
            slot_id: id,
            deconfigure: false,
        };
        self.command(h, cmd).await.map_err(|e| xerr(e, timeout))?;
        self.slots[i].eps[e].toggle_pending = false;
        Ok(())
    }
}
