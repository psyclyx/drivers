//! One USB isochronous transaction per TD, independent of DMA fragmentation.

use super::{BulkResult, Bus, BusAddr, XhciModel, rd};
use crate::layout::*;

#[derive(Clone, Copy)]
struct Fragment {
    at: u64,
    buffer: BusAddr,
    len: usize,
    ctl: u32,
}

impl XhciModel {
    // A deadline is absolute. When the virtual clock advances several
    // microframes, service every due TD without moving the next deadline.
    fn isoch_deadline(&mut self, slot: u8, dci: u8, ctl: u32) -> Option<bool> {
        let ep = &mut self.slots[slot as usize].eps[dci as usize];
        let mut target = ep.iso_next;
        let mut missed = false;
        if ctl & TRB_SIA == 0 {
            let requested = u64::from(ctl >> 20) & 0x7ff;
            let delta = requested.wrapping_sub(target >> 3) & 0x7ff;
            if delta > 895 {
                missed = true;
            } else if delta != 0 {
                target = ((target >> 3) + delta) << 3;
            }
        }
        let deadline = sim::Instant::from_nanos(target.saturating_mul(125_000));
        if deadline > self.now {
            ep.retry = Some(deadline);
            self.schedule_xfer(deadline);
            return None;
        }
        ep.iso_next = target + (1 << ep.interval.min(15));
        Some(missed)
    }

    // A legal TD fits in 24 bits. Bound malformed chains independently
    // of transfer length so a chain of empty TRBs cannot spin.
    fn fragments(&mut self, bus: &Bus, slot: u8, dci: u8) -> Option<(Vec<Fragment>, usize)> {
        let mut parts = Vec::new();
        let mut size = 0;
        for _ in 0..4096 {
            let ep = &self.slots[slot as usize].eps[dci as usize];
            let trb = rd(bus, ep.deq);
            let ctl = trb[3];
            if (ctl & TRB_C != 0) != ep.ccs
                || trb_type(ctl)
                    != if parts.is_empty() {
                        TRB_ISOCH
                    } else {
                        TRB_NORMAL
                    }
            {
                return None;
            }
            let len = trb_len(trb[2]) as usize;
            let buffer = BusAddr(u64::from(trb[0]) | (u64::from(trb[1]) << 32));
            size += len;
            if size > 0xff_ffff || (buffer.0 & 0xffff) as usize + len > 0x1_0000 {
                return None;
            }
            parts.push(Fragment {
                at: ep.deq,
                buffer,
                len,
                ctl,
            });
            self.advance_deq(bus, slot, dci);
            if ctl & TRB_CH == 0 {
                return Some((parts, size));
            }
        }
        None
    }

    // Return a short event on the TRB containing the final byte. The
    // residual is relative to this fragment, never the entire chain.
    fn write_isoch(bus: &mut Bus, parts: &[Fragment], mut data: &[u8]) -> (Fragment, u32, u32) {
        for &part in parts {
            let n = data.len().min(part.len);
            if n != 0 {
                bus.write(part.buffer, &data[..n]);
            }
            if n < part.len {
                return (part, (part.len - n) as u32, CC_SHORT_PACKET);
            }
            data = &data[n..];
        }
        (parts[parts.len() - 1], 0, CC_SUCCESS)
    }

    fn isoch_io(
        &mut self,
        bus: &mut Bus,
        slot: u8,
        dci: u8,
        parts: &[Fragment],
        bytes: usize,
    ) -> (Fragment, u32, u32) {
        let ep_type = self.slots[slot as usize].eps[dci as usize].ep_type;
        let address = Self::ep_address(ep_type, dci);
        let first = parts[0];
        let error = |code| (first, first.len as u32, code);
        let Some(device) = self.device_for_slot(slot, ep_type) else {
            return error(CC_USB_TRANSACTION_ERROR);
        };
        let result = if ep_type == 5 {
            device.bulk_in_stream(address, 0, bytes)
        } else {
            let mut data = vec![0; bytes];
            let mut offset = 0;
            for part in parts {
                if part.len != 0 {
                    bus.read(part.buffer, &mut data[offset..offset + part.len]);
                    offset += part.len;
                }
            }
            device.bulk_out_stream(address, 0, &data)
        };
        match result {
            BulkResult::Ok(data) if ep_type == 5 => {
                if data.len() > bytes {
                    error(CC_BABBLE)
                } else {
                    Self::write_isoch(bus, parts, &data)
                }
            }
            BulkResult::Ok(_) => (parts[parts.len() - 1], 0, CC_SUCCESS),
            BulkResult::Babble => error(CC_BABBLE),
            BulkResult::Nak => error(CC_MISSED_SERVICE),
            BulkResult::Stall | BulkResult::TransactionError => error(CC_USB_TRANSACTION_ERROR),
        }
    }

    pub(super) fn serve_isoch(&mut self, bus: &mut Bus, slot: u8, dci: u8, trb: [u32; 4]) -> bool {
        let Some(missed) = self.isoch_deadline(slot, dci, trb[3]) else {
            return false;
        };
        let deq = self.slots[slot as usize].eps[dci as usize].deq;
        if missed || std::mem::take(&mut self.faults.isoch_transaction_error) {
            let code = if missed {
                CC_MISSED_SERVICE
            } else {
                CC_USB_TRANSACTION_ERROR
            };
            self.transfer_event(bus, slot, dci, deq, trb_len(trb[2]), code, false);
            self.advance_deq(bus, slot, dci);
            if trb[3] & TRB_CH != 0 {
                // Keep the tail owned until a separate terminal event.
                let ep = &mut self.slots[slot as usize].eps[dci as usize];
                let at = self.now + self.cfg.transfer_latency;
                ep.iso_failed = true;
                ep.retry = Some(at);
                self.schedule_xfer(at);
                return false;
            }
            return true;
        }
        let Some((parts, bytes)) = self.fragments(bus, slot, dci) else {
            self.transfer_event(bus, slot, dci, deq, trb_len(trb[2]), CC_TRB_ERROR, false);
            self.halt_ep(bus, slot, dci);
            return false;
        };
        let (event, residual, code) = self.isoch_io(bus, slot, dci, &parts, bytes);
        let last = parts[parts.len() - 1];
        let failed = !matches!(code, CC_SUCCESS | CC_SHORT_PACKET);
        if failed || event.ctl & TRB_IOC != 0 || (residual != 0 && event.ctl & TRB_ISP != 0) {
            self.transfer_event(bus, slot, dci, event.at, residual, code, false);
        }
        if event.at != last.at && last.ctl & TRB_IOC != 0 && (failed || self.cfg.spurious_success) {
            self.transfer_event(bus, slot, dci, last.at, 0, CC_SUCCESS, false);
        }
        true
    }
}
