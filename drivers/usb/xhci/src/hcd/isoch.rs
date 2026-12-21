//! Explicit-frame and ASAP isochronous transfers.

use super::{
    Barrier, DeviceHandle, DmaBuffer, Duration, IsochStart, Mmio, Transfer, TransferError, XSpeed,
    XhciHost, xerr,
};
use crate::regs::Hccparams1;
use crate::wire::{CompletionCode, IsochWindow};
use crate::xfer::IsochRequest;

/// Negotiated endpoint geometry together with a fresh Frame ID window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsochTiming {
    /// Interval exponent from the Endpoint Context, in 125 µs units.
    pub interval: u8,
    /// Maximum bytes per service interval, after companion processing.
    pub max_payload: u32,
    /// Legal Frame IDs at the instant MFINDEX was sampled.
    pub window: IsochWindow,
    /// Host can honor Frame IDs inside a running stream (HCCPARAMS1.CFC).
    pub contiguous: bool,
}

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    XhciHost<M, D, SLOTS, EPS, Q>
{
    fn iso_endpoint(
        &self,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<(usize, usize), TransferError> {
        let i = self.slot_index(dev)?;
        let Some(e) = self.endpoint_index(i, endpoint)? else {
            return Err(TransferError::Unsupported);
        };
        let ep = self.slots[i].eps[e];
        if !ep.isoch {
            return Err(TransferError::Unsupported);
        }
        if ep.toggle_pending || ep.halted.is_some() {
            return Err(TransferError::Busy);
        }
        Ok((i, e))
    }

    fn contiguous_frame_ids(&self) -> bool {
        self.ctrl.capabilities().hccparams1.is_set(Hccparams1::CFC)
    }

    /// Sample the controller's scheduling window for a configured,
    /// locally owned isochronous endpoint.
    pub fn isoch_timing(
        &self,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<IsochTiming, TransferError> {
        let (i, e) = self.iso_endpoint(dev, endpoint)?;
        let ep = self.slots[i].eps[e];
        Ok(IsochTiming {
            interval: ep.interval,
            max_payload: ep.max_payload,
            window: self
                .ctrl
                .isoch_window()
                .map_err(|e| xerr(e, Duration::ZERO))?,
            contiguous: self.contiguous_frame_ids(),
        })
    }

    /// Publish one or more consecutive service intervals and ring the
    /// endpoint once. All transfers must target that endpoint. Each cookie
    /// gets its own completion, including errors and missed intervals.
    ///
    /// `Frame` is in milliseconds modulo 2048. The batch must fit entirely
    /// in a fresh scheduling window. A host without CFC honors a Frame ID
    /// only for the first TD of an idle stream, then uses SIA. Continue
    /// such a stream with `Asap` while previous TDs are still outstanding.
    /// Keep every payload mapped until completed or cancelled. No TD is
    /// published on error.
    pub fn submit_isoch_batch<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        transfers: &[Transfer],
        start: IsochStart,
    ) -> Result<(), TransferError> {
        let first = transfers.first().ok_or(TransferError::Unsupported)?;
        let (i, e) = self.iso_endpoint(dev, first.endpoint)?;
        let ep = self.slots[i].eps[e];
        if transfers
            .iter()
            .any(|x| x.endpoint != first.endpoint || x.data.len > ep.max_payload)
        {
            return Err(TransferError::Unsupported);
        }
        let cfc = self.contiguous_frame_ids();
        if let IsochStart::Frame(frame) = start {
            if !cfc && self.slots[i].rings[e].in_flight() != 0 {
                return Err(TransferError::Busy);
            }
            let window = self
                .ctrl
                .isoch_window()
                .map_err(|e| xerr(e, Duration::ZERO))?;
            if !window.contains_batch(frame, ep.interval, transfers.len()) {
                return Err(TransferError::Host(
                    CompletionCode::MissedServiceError.raw(),
                ));
            }
        }
        let s = &mut self.slots[i];
        let superspeed = matches!(s.speed, XSpeed::Super | XSpeed::SuperPlus);
        let requests = transfers
            .iter()
            .enumerate()
            .map(|(index, xfer)| IsochRequest {
                buffer: xfer.data.addr,
                len: xfer.data.len,
                dir_in: xfer.endpoint & 0x80 != 0,
                max_packet: ep.max_packet & 0x7ff,
                max_burst: if superspeed { ep.max_burst } else { 0 },
                superspeed,
                frame: match start {
                    // contains_batch bounds the entire series to 895 ms.
                    IsochStart::Frame(f) if cfc || index == 0 => {
                        Some(((f & 0x7ff) + (((index << ep.interval) >> 3) as u16)) & 0x7ff)
                    }
                    _ => None,
                },
                token: xfer.token,
                interrupter: 0,
            });
        // Other endpoints, commands and port changes share this ring.
        let events = self.intr.ring();
        let budget = (events.segments() * events.per_segment() / 2) as usize;
        s.rings[e]
            .queue_isoch_iter(hal, requests, budget)
            .map_err(|e| xerr(e, Duration::ZERO))?;
        self.ctrl.doorbells().ring(hal, dev.0, ep.dci, 0);
        Ok(())
    }
}
