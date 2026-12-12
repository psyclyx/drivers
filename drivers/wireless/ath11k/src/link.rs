//! The HTC/WMI command channel over the Copy Engines: [`Link`] owns the
//! [`Htc`] endpoint state and the pipes, and offers the sync primitives
//! (send a frame, poll one received frame) under thin `async` wrappers
//! (wait for HTC ready, connect a service, send a WMI command and wait
//! for an event). The register handle and the hal come with each call:
//! a link lives in the data context and borrows the BAR only to ring
//! doorbells.

use hw::wait::{Bound, Paced};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, Sleep};

use crate::ce::{RxPipe, TxPipe};
use crate::error::{Error, Invalid, Result, Wait};
use crate::htc::{Htc, HtcRx};
use crate::wire::htc::{HDR_LEN, Ready, svc};
use crate::wire::wmi;

/// The most Copy Engines a chip has (QCN9274: 16).
pub const MAX_PIPES: usize = 16;

/// Every pipe slot of a link, by CE number: sends, receives.
pub type Pipes<D> = (
    [Option<TxPipe<D>>; MAX_PIPES],
    [Option<RxPipe<D>>; MAX_PIPES],
);

/// What [`Link::poll`] received, with ranges into the caller's buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rx {
    /// An HTC control event (ready, connected, suspend) or nothing.
    Htc(HtcRx),
    /// A WMI event on a WMI control endpoint: id and body range.
    Wmi {
        /// Endpoint.
        eid: u8,
        /// `WMI_CMD_HDR_CMD_ID`.
        id: u32,
        /// Body start.
        start: usize,
        /// Body end.
        end: usize,
    },
    /// Payload for another service (HTT, pktlog): its range.
    Data {
        /// Endpoint.
        eid: u8,
        /// Service.
        service: u16,
        /// Payload start.
        start: usize,
        /// Payload end.
        end: usize,
    },
}

/// HTC over a chip's Copy Engine pipes.
#[derive(Debug)]
pub struct Link<D> {
    htc: Htc,
    tx: [Option<TxPipe<D>>; MAX_PIPES],
    rx: [Option<RxPipe<D>>; MAX_PIPES],
    /// Round-robin start for [`poll`](Self::poll).
    next_rx: usize,
}

impl<D: DmaBuffer> Link<D> {
    /// A link with no pipes yet.
    #[must_use]
    pub fn new(htc: Htc) -> Self {
        Self {
            htc,
            tx: [const { None }; MAX_PIPES],
            rx: [const { None }; MAX_PIPES],
            next_rx: 0,
        }
    }

    /// The HTC state.
    pub const fn htc(&self) -> &Htc {
        &self.htc
    }
    /// The HTC state, mutably.
    pub fn htc_mut(&mut self) -> &mut Htc {
        &mut self.htc
    }
    /// Add a send pipe.
    pub fn add_tx(&mut self, p: TxPipe<D>) {
        let i = p.ce() as usize;
        self.tx[i] = Some(p);
    }
    /// Add a receive pipe.
    pub fn add_rx(&mut self, p: RxPipe<D>) {
        let i = p.ce() as usize;
        self.rx[i] = Some(p);
    }
    /// Send pipe `ce`.
    pub fn tx(&mut self, ce: u8) -> Option<&mut TxPipe<D>> {
        self.tx.get_mut(ce as usize)?.as_mut()
    }
    /// Receive pipe `ce`.
    pub fn rx(&mut self, ce: u8) -> Option<&mut RxPipe<D>> {
        self.rx.get_mut(ce as usize)?.as_mut()
    }

    /// `ath11k_ce_rx_post_buf()`: post every owed receive buffer.
    pub fn replenish<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, mmio: &M) -> Result<u32> {
        let mut n = 0;
        for p in self.rx.iter_mut().flatten() {
            n += p.replenish(b, mmio)?;
        }
        Ok(n)
    }

    /// Reap every send the target consumed (`ath11k_ce_tx_process_cb()`;
    /// the staging slots are the pipe's, so nothing goes back).
    pub fn reap(&mut self) -> Result<u32> {
        let mut n = 0;
        for p in self.tx.iter_mut().flatten() {
            while p.complete()?.is_some() {
                n += 1;
            }
        }
        Ok(n)
    }

    /// `ath11k_htc_send()`: frame `payload` for endpoint `eid` (in
    /// `scratch`) and send it on the endpoint's pipe. Credits taken for a
    /// send the pipe refuses are given back.
    pub fn send<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        mmio: &M,
        eid: u8,
        payload: &[u8],
        scratch: &mut [u8],
    ) -> Result<()> {
        let ep = *self.htc.endpoint(eid).ok_or(Invalid::Endpoint(eid))?;
        let n = self.htc.frame(eid, payload, scratch)?;
        let Some(p) = self
            .tx
            .get_mut(ep.ul_pipe as usize)
            .and_then(Option::as_mut)
        else {
            self.htc.refund(eid, payload.len());
            return Err(Invalid::NoSuchPipe(ep.ul_pipe).into());
        };
        // Free what the target consumed before claiming a slot.
        while p.complete()?.is_some() {}
        if let Err(e) = p.send_bytes(b, mmio, &scratch[..n], u16::from(eid)) {
            self.htc.refund(eid, payload.len());
            return Err(e);
        }
        Ok(())
    }

    /// `ath11k_wmi_cmd_send_nowait()`: a WMI command `id` with `tlvs` on
    /// endpoint `eid`.
    #[allow(clippy::too_many_arguments)]
    pub fn send_wmi<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        mmio: &M,
        eid: u8,
        id: u32,
        tlvs: &[(u16, &[u8])],
        scratch: &mut [u8],
    ) -> Result<()> {
        let (msg, frame) = scratch.split_at_mut(scratch.len() / 2);
        let n = wmi::build(msg, id, tlvs)?;
        self.send(b, mmio, eid, &msg[..n], frame)
    }

    /// One received frame from any pipe, copied into `buf` and run through
    /// HTC. `None`: nothing received.
    pub fn poll<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        mmio: &M,
        buf: &mut [u8],
    ) -> Result<Option<Rx>> {
        for k in 0..MAX_PIPES {
            let i = (self.next_rx + k) % MAX_PIPES;
            let Some(p) = self.rx[i].as_mut() else {
                continue;
            };
            let Some(r) = p.recv(b, mmio, buf)? else {
                continue;
            };
            self.next_rx = (i + 1) % MAX_PIPES;
            let rx = self.htc.on_frame(&buf[..r.len])?;
            return Ok(Some(match rx {
                HtcRx::Data { eid, start, end } => {
                    let service = self.htc.endpoint(eid).map_or(0, |e| e.service);
                    if svc::is_wmi_control(service) {
                        let (id, body) = wmi::split(&buf[start..end])?;
                        let start = end - body.len();
                        Rx::Wmi {
                            eid,
                            id,
                            start,
                            end,
                        }
                    } else {
                        Rx::Data {
                            eid,
                            service,
                            start,
                            end,
                        }
                    }
                }
                other => Rx::Htc(other),
            }));
        }
        Ok(None)
    }

    #[allow(clippy::too_many_arguments)]
    /// Poll until `want` says a received frame is the one, under `bound`;
    /// every other frame goes to `deliver`.
    async fn wait_for<H: Sleep + Diag + Barrier + ?Sized, M: Mmio, T>(
        &mut self,
        hal: &H,
        mmio: &M,
        what: Wait,
        bound: Bound,
        buf: &mut [u8],
        mut want: impl FnMut(&Rx, &[u8]) -> Option<T>,
        deliver: &mut impl FnMut(Rx, &[u8]),
    ) -> Result<T> {
        let mut w = Paced::start(hal, what, bound);
        loop {
            while let Some(rx) = self.poll(hal, mmio, buf)? {
                if let Some(t) = want(&rx, buf) {
                    return Ok(w.ready(t));
                }
                deliver(rx, buf);
            }
            gone_check(mmio)?;
            w.not_yet_unread().await?;
        }
    }

    /// `ath11k_htc_wait_target()`: post receive buffers, then wait for
    /// the target's READY.
    pub async fn wait_ready<H: Hal + ?Sized, M: Mmio>(
        &mut self,
        hal: &H,
        mmio: &M,
        bound: Bound,
        buf: &mut [u8],
    ) -> Result<Ready> {
        self.replenish(hal, mmio)?;
        self.wait_for(
            hal,
            mmio,
            Wait::HtcReady,
            bound,
            buf,
            |rx, _| match rx {
                Rx::Htc(HtcRx::Ready(r)) => Some(*r),
                _ => None,
            },
            &mut |_, _| {},
        )
        .await
    }

    /// `ath11k_htc_connect_service()`: connect `service`, returning its
    /// endpoint.
    pub async fn connect<H: Hal + ?Sized, M: Mmio>(
        &mut self,
        hal: &H,
        mmio: &M,
        service: u16,
        bound: Bound,
        buf: &mut [u8],
    ) -> Result<u8> {
        let mut req = [0u8; HDR_LEN + 16];
        let n = self.htc.connect_request(service, &mut req)?;
        let ep0 = *self.htc.endpoint(0).ok_or(Invalid::Endpoint(0))?;
        let p = self
            .tx
            .get_mut(ep0.ul_pipe as usize)
            .and_then(Option::as_mut)
            .ok_or(Invalid::NoSuchPipe(ep0.ul_pipe))?;
        while p.complete()?.is_some() {}
        p.send_bytes(hal, mmio, &req[..n], 0)?;
        self.wait_for(
            hal,
            mmio,
            Wait::HtcConnect,
            bound,
            buf,
            |rx, _| match rx {
                Rx::Htc(HtcRx::Connected { eid, service: s }) if *s == service => Some(*eid),
                _ => None,
            },
            &mut |_, _| {},
        )
        .await
    }

    /// `ath11k_htc_start()`: send SETUP_COMPLETE_EX.
    pub fn start<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, mmio: &M) -> Result<()> {
        let mut msg = [0u8; HDR_LEN + 12];
        let n = self.htc.setup_complete(&mut msg)?;
        let ep0 = *self.htc.endpoint(0).ok_or(Invalid::Endpoint(0))?;
        let p = self
            .tx
            .get_mut(ep0.ul_pipe as usize)
            .and_then(Option::as_mut)
            .ok_or(Invalid::NoSuchPipe(ep0.ul_pipe))?;
        while p.complete()?.is_some() {}
        p.send_bytes(b, mmio, &msg[..n], 0)?;
        Ok(())
    }

    /// Wait for WMI event `id` on any endpoint; returns its body range in
    /// `buf`. Other frames go to `deliver`.
    pub async fn wmi_event<H: Hal + ?Sized, M: Mmio>(
        &mut self,
        hal: &H,
        mmio: &M,
        id: u32,
        bound: Bound,
        buf: &mut [u8],
        deliver: &mut impl FnMut(Rx, &[u8]),
    ) -> Result<(usize, usize)> {
        self.wait_for(
            hal,
            mmio,
            Wait::WmiEvent,
            bound,
            buf,
            |rx, _| match rx {
                Rx::Wmi {
                    id: got,
                    start,
                    end,
                    ..
                } if *got == id => Some((*start, *end)),
                _ => None,
            },
            deliver,
        )
        .await
    }

    /// `ath11k_wmi_cmd_send()`: send a WMI command, waiting (and polling
    /// received frames, whose credit reports make room) while the
    /// endpoint has no credit or its pipe no slot.
    #[allow(clippy::too_many_arguments)]
    pub async fn wmi_send<H: Hal + ?Sized, M: Mmio>(
        &mut self,
        hal: &H,
        mmio: &M,
        eid: u8,
        id: u32,
        tlvs: &[(u16, &[u8])],
        bound: Bound,
        buf: &mut [u8],
        deliver: &mut impl FnMut(Rx, &[u8]),
    ) -> Result<()> {
        let mut w = Paced::start(hal, Wait::WmiSend, bound);
        loop {
            match self.send_wmi(hal, mmio, eid, id, tlvs, buf) {
                Ok(()) => {
                    w.ready(());
                    return Ok(());
                }
                Err(Error::Invalid(Invalid::NoCredit | Invalid::RingFull)) => {}
                Err(e) => return Err(e),
            }
            while let Some(rx) = self.poll(hal, mmio, buf)? {
                deliver(rx, buf);
            }
            gone_check(mmio)?;
            w.not_yet_unread().await?;
        }
    }

    /// Give every pipe's buffers back.
    pub fn into_pipes(self) -> Pipes<D> {
        (self.tx, self.rx)
    }
}

/// `MHISTATUS` (BAR offset 0x48): readable in every power state, so a
/// wait whose condition lives in DMA memory reads it to notice a device
/// that left the bus (all ones) instead of running out its bound.
pub(crate) const PRESENCE: usize = 0x48;

/// [`Error::Gone`] when the presence register reads all ones.
#[inline]
pub(crate) fn gone_check<M: Mmio>(mmio: &M) -> Result<()> {
    if mmio.read32(PRESENCE) == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(())
    }
}
