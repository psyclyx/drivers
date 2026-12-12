//! A non-control endpoint's data path (`gadget.c`: `dwc3_prepare_trbs()`,
//! `dwc3_prepare_one_trb()`, `dwc3_gadget_ep_reclaim_completed_trb()`,
//! `dwc3_gadget_ep_cleanup_completed_requests()`,
//! `dwc3_gadget_ep_cleanup_cancelled_requests()`): the endpoint's TRB ring
//! in caller memory and its requests, as one value the endpoint's owner
//! keeps. It touches no register: commands (Start, Update and End
//! Transfer, stalls) go through the [`Gadget`](crate::gadget::Gadget), which
//! owns `DEPCMD` and the PHY state Linux guards around it.
//!
//! A request is one or more [`Segment`]s the caller mapped; the endpoint
//! never sees the payload. Each segment becomes a TRB, chained, with an
//! extra TRB into the gadget's bounce buffer for a zero-length packet or an
//! OUT transfer that is not a whole number of packets
//! (`dwc3_needs_extra_trb()`). All of a request's TRBs are written at
//! once; when they do not fit, [`Invalid::RingFull`] asks the caller to
//! retry after completions (Linux parks the request on `pending_list`).

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Segment};
use usb::wire::ch9::EndpointDescriptor;

use crate::error::{Invalid, Result, Unsupported};
use crate::wire::cmd::{DEPCMD_ENDTRANSFER, EpType};
use crate::wire::event::{
    DEPEVT_STATUS_BUSERR, DEPEVT_STATUS_LST, DEPEVT_STATUS_SHORT, DepEvt, EpEvent,
};
use crate::wire::trb::{
    LINK_SLOT, RING_BYTES, TRB_SIZE, Trb, TrbCtrl, TrbStatus, TrbType, next_slot, prev_slot,
    trbs_left,
};

/// How a request ended (the `status` its `->complete()` would see).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Status {
    /// 0.
    Ok,
    /// `-ECONNRESET`: a bus error, or dequeued by the caller.
    ConnReset,
    /// `-ESHUTDOWN`: the endpoint was flushed or disabled.
    Shutdown,
    /// `-EPIPE`: cancelled by a halt.
    Stalled,
    /// `-EXDEV`: a missed isochronous interval.
    MissedIsoc,
}

/// A finished request.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Completion {
    /// The caller's cookie.
    pub cookie: u32,
    /// Bytes asked for.
    pub length: u32,
    /// Bytes moved (`request.actual`).
    pub actual: u32,
    /// How it ended.
    pub status: Status,
}

/// One request to queue.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a> {
    /// The buffer, as the caller mapped it. A zero-length request is one
    /// empty segment.
    pub segments: &'a [Segment],
    /// The caller's name for it, returned in its [`Completion`].
    pub cookie: u32,
    /// `request.zero`: end an IN transfer that is a whole number of
    /// packets with a zero-length packet.
    pub zero: bool,
    /// `request.short_not_ok`: an OUT short packet is an error (interrupt
    /// on it, `ISP_IMI`).
    pub short_not_ok: bool,
    /// `request.no_interrupt`: no `IOC` on the last TRB (it completes with
    /// a later one).
    pub no_interrupt: bool,
}

impl<'a> Request<'a> {
    /// A plain request over `segments`.
    #[must_use]
    pub const fn new(segments: &'a [Segment], cookie: u32) -> Self {
        Self {
            segments,
            cookie,
            zero: false,
            short_not_ok: false,
            no_interrupt: false,
        }
    }
}

/// Which TRBs a request takes (`dwc3_needs_extra_trb()`,
/// `dwc3_prepare_last_sg()`): one per segment unless it is a zero-length
/// OUT, plus a bounce TRB for a zero-length packet after a whole number of
/// IN packets (`zero`), for an OUT transfer that is not a whole number of
/// packets ("MPS OUT transfer alignment"), and as the whole of a
/// zero-length OUT. Pure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RequestShape {
    /// TRBs for the segments.
    pub normal: bool,
    /// The bounce TRB at the end.
    pub bounce: bool,
    /// Its length: 0 for a zero-length IN packet, `mps - (total % mps)` for
    /// OUT alignment (a whole packet for a zero-length OUT).
    pub bounce_len: u32,
}

impl RequestShape {
    /// The shape of a request of `total` bytes on an endpoint of `mps`.
    #[must_use]
    pub const fn new(dir_in: bool, mps: u16, total: u32, zero: bool) -> Self {
        let mps = mps as u32;
        let rem = if mps == 0 { 0 } else { total % mps };
        let extra = (total != 0 && zero && rem == 0) || (!dir_in && rem != 0);
        let normal = dir_in || total != 0;
        let bounce = extra || (!dir_in && total == 0);
        Self {
            normal,
            bounce,
            bounce_len: if dir_in || !bounce { 0 } else { mps - rem },
        }
    }
    /// TRBs for a request of `nseg` segments.
    #[must_use]
    pub const fn trbs(&self, nseg: usize) -> usize {
        (if self.normal { nseg } else { 0 }) + if self.bounce { 1 } else { 0 }
    }
}
/// Why a started request is waiting for End Transfer to finish.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Slot {
    /// On the ring, the controller may be working on it.
    Started,
    /// Cancelled (`DWC3_REQUEST_STATUS_DEQUEUED`/`STALLED`): given back
    /// with this status once End Transfer completes.
    Cancelled(Status),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Req {
    cookie: u32,
    length: u32,
    remaining: u32,
    trbs: u16,
    no_interrupt: bool,
    slot: Slot,
}

const EMPTY: Req = Req {
    cookie: 0,
    length: 0,
    remaining: 0,
    trbs: 0,
    no_interrupt: false,
    slot: Slot::Started,
};

/// What handling an endpoint event asks of the owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EpUpdate {
    /// Requests given back (through the `complete` callback).
    pub completed: u32,
    /// End Transfer finished and a protocol halt was being cleared: call
    /// [`Gadget::finish_clear_halt`](crate::gadget::Gadget::finish_clear_halt)
    /// (Linux `DWC3_EP_PENDING_CLEAR_STALL`).
    pub clear_stall_due: bool,
    /// The transfer is no longer started: the next queue needs Start
    /// Transfer ([`Gadget::kick`](crate::gadget::Gadget::kick) issues it).
    pub stopped: bool,
}

/// One bulk or interrupt endpoint: its TRB ring (`D`, [`RING_BYTES`],
/// 16-byte aligned), up to `N` requests in flight, and the transfer state
/// (`DWC3_EP_TRANSFER_STARTED`, `END_TRANSFER_PENDING`, the resource
/// index).
#[derive(Debug)]
pub struct Endpoint<D, const N: usize = 32> {
    ring: D,
    desc: EndpointDescriptor,
    number: u8,
    kind: EpType,
    max_packet: u16,
    max_burst: u8,
    bounce: u64,
    enq: u8,
    deq: u8,
    pub(crate) enabled: bool,
    pub(crate) started: bool,
    pub(crate) start_submitted: bool,
    pub(crate) end_pending: bool,
    pub(crate) pending_clear_stall: bool,
    pub(crate) resource: u8,
    reqs: [Req; N],
    head: usize,
    count: usize,
}

impl<D: DmaBuffer, const N: usize> Endpoint<D, N> {
    /// An endpoint for `desc` (bulk or interrupt) with `max_burst` (the
    /// SuperSpeed companion's `bMaxBurst + 1`, 1 otherwise) over `ring`.
    /// Touches nothing; [`Gadget::enable`](crate::gadget::Gadget::enable)
    /// configures it.
    pub fn new(ring: D, desc: EndpointDescriptor, max_burst: u8) -> Result<Self> {
        if ring.len() < RING_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: RING_BYTES,
                have: ring.len(),
            }
            .into());
        }
        if !ring.bus_addr().is_aligned(16) {
            return Err(Invalid::BufferMisaligned { align: 16 }.into());
        }
        let kind = EpType::from_attributes(desc.attributes);
        match kind {
            EpType::Bulk | EpType::Interrupt => {}
            EpType::Isochronous => return Err(Unsupported::Isochronous.into()),
            EpType::Control => return Err(Invalid::EndpointType.into()),
        }
        let n = desc.address & 0x0f;
        if n == 0 || N == 0 || N > usize::from(LINK_SLOT) {
            return Err(Invalid::Endpoint(n << 1).into());
        }
        let number = (n << 1) | u8::from(desc.address & 0x80 != 0);
        Ok(Self {
            ring,
            desc,
            number,
            kind,
            max_packet: desc.max_packet_size & 0x7ff,
            max_burst: max_burst.clamp(1, 16),
            bounce: 0,
            enq: 0,
            deq: 0,
            enabled: false,
            started: false,
            start_submitted: false,
            end_pending: false,
            pending_clear_stall: false,
            resource: 0,
            reqs: [EMPTY; N],
            head: 0,
            count: 0,
        })
    }

    /// The physical endpoint number (`2 * n + direction`).
    #[must_use]
    pub const fn number(&self) -> u8 {
        self.number
    }
    /// Is this an IN endpoint?
    #[must_use]
    pub const fn is_in(&self) -> bool {
        self.number & 1 == 1
    }
    /// The endpoint type.
    #[must_use]
    pub const fn kind(&self) -> EpType {
        self.kind
    }
    /// The descriptor it was built from.
    #[must_use]
    pub const fn descriptor(&self) -> &EndpointDescriptor {
        &self.desc
    }
    /// wMaxPacketSize bits 10:0.
    #[must_use]
    pub const fn max_packet(&self) -> u16 {
        self.max_packet
    }
    /// The burst size (1..=16).
    #[must_use]
    pub const fn max_burst(&self) -> u8 {
        self.max_burst
    }
    /// Is it enabled?
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        self.enabled
    }
    /// Is a transfer started on it (`DWC3_EP_TRANSFER_STARTED`)?
    #[must_use]
    pub const fn is_started(&self) -> bool {
        self.started
    }
    /// Is an End Transfer completion awaited?
    #[must_use]
    pub const fn end_pending(&self) -> bool {
        self.end_pending
    }
    /// Requests on the ring (started or cancelled).
    #[must_use]
    pub const fn in_flight(&self) -> usize {
        self.count
    }
    /// The transfer resource index Start Transfer returned.
    #[must_use]
    pub const fn resource(&self) -> u8 {
        self.resource
    }
    /// `(enqueue, dequeue)` slots, for tests and tracing.
    #[must_use]
    pub const fn indices(&self) -> (u8, u8) {
        (self.enq, self.deq)
    }
    /// Bus address of the ring.
    #[must_use]
    pub fn ring_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Bus address of the TRB in `slot`.
    #[must_use]
    pub fn trb_addr(&self, slot: u8) -> u64 {
        self.ring.bus_addr().0 + u64::from(slot) * TRB_SIZE as u64
    }
    /// Free TRB slots (`dwc3_calc_trbs_left()`).
    #[must_use]
    pub fn trbs_left(&self) -> u32 {
        let busy = self.count > 0 && self.reqs[self.head].trbs > 0;
        trbs_left(self.enq, self.deq, busy)
    }
    /// The TRB address of the first request on the ring (where Start
    /// Transfer points), or the enqueue slot when there is none.
    #[must_use]
    pub fn start_trb(&self) -> u64 {
        self.trb_addr(self.deq)
    }

    fn write_trb<B: Barrier + ?Sized>(&mut self, hal: &B, slot: u8, t: &Trb) {
        let off = usize::from(slot) * TRB_SIZE;
        let b = t.to_bytes();
        self.ring.write_bytes(off, &b[..12]);
        self.ring.sync_for_device(off, 12);
        // "software must ensure that the rest of the TRB is valid before
        // setting the HWO field" (dwc3_prepare_one_trb()'s wmb()).
        hal.fence(Fence::DmaWrite);
        self.ring.write_u32_le(off + 12, t.ctrl.0);
        self.ring.sync_for_device(off + 12, 4);
    }

    fn read_trb(&self, slot: u8) -> Trb {
        let off = usize::from(slot) * TRB_SIZE;
        self.ring.sync_for_cpu(off, TRB_SIZE);
        let mut b = [0u8; TRB_SIZE];
        self.ring.read_bytes(off, &mut b);
        Trb::from_bytes(&b)
    }

    fn clear_hwo(&mut self, slot: u8, t: &Trb) {
        let off = usize::from(slot) * TRB_SIZE + 12;
        self.ring.write_u32_le(off, t.ctrl.without(TrbCtrl::HWO).0);
        self.ring.sync_for_device(off, 4);
    }

    /// `__dwc3_gadget_ep_enable()`'s ring set-up: zero the ring, put the
    /// Link TRB in the last slot ("The HWO bit is never reset") and reset
    /// the indices. Slot 0 stays a no-op TRB (HWO clear) for the Start
    /// Transfer the gadget issues next. [`Gadget::enable`](crate::gadget::Gadget::enable)
    /// calls it; a caller rebuilding an endpoint value (or a bench) may too.
    /// `bounce` is [`Gadget::bounce`](crate::gadget::Gadget::bounce)'s address.
    pub fn reset_ring<B: Barrier + ?Sized>(&mut self, hal: &B, bounce: u64) {
        self.bounce = bounce;
        self.ring.zero(0, RING_BYTES);
        let link = Trb::link(self.ring.bus_addr().0);
        let off = usize::from(LINK_SLOT) * TRB_SIZE;
        self.ring.write_bytes(off, &link.to_bytes());
        self.ring.sync_for_device(0, RING_BYTES);
        hal.fence(Fence::DmaWrite);
        self.enq = 0;
        self.deq = 0;
        self.head = 0;
        self.count = 0;
        self.enabled = true;
        self.started = false;
        self.start_submitted = false;
        self.end_pending = false;
        self.pending_clear_stall = false;
        self.resource = 0;
    }

    /// Put a request's TRBs on the ring (`dwc3_prepare_trbs()` for one
    /// request; linear and scatter-gather alike). Each TRB is written with
    /// `HWO` last, after a write fence, and synced for the device. The
    /// controller sees them after [`Gadget::kick`](crate::gadget::Gadget::kick).
    pub fn queue<B: Barrier + ?Sized>(&mut self, hal: &B, req: &Request<'_>) -> Result<()> {
        if !self.enabled {
            return Err(Invalid::NotEnabled.into());
        }
        let nseg = req.segments.len();
        if nseg == 0 || nseg >= usize::from(LINK_SLOT) {
            return Err(Invalid::Request.into());
        }
        if self.count == N {
            return Err(Invalid::RingFull.into());
        }
        let total = req
            .segments
            .iter()
            .fold(0u32, |a, s| a.saturating_add(s.len));
        let dir_in = self.is_in();
        let shape = RequestShape::new(dir_in, self.max_packet, total, req.zero);
        let (normal, last_bounce) = (shape.normal, shape.bounce);
        let ntrbs = shape.trbs(nseg);
        if self.trbs_left() < ntrbs as u32 {
            return Err(Invalid::RingFull.into());
        }
        let flags = |chain: bool| {
            let mut c = TrbCtrl(0)
                .with(TrbCtrl::TRBCTL, TrbType::Normal as u32)
                .with(TrbCtrl::HWO, 1);
            if !dir_in {
                // Continue on Short Packet (not stream capable).
                c = c.with(TrbCtrl::CSP, 1);
                if req.short_not_ok {
                    c = c.with(TrbCtrl::ISP_IMI, 1);
                }
            }
            if !req.no_interrupt && !chain {
                c = c.with(TrbCtrl::IOC, 1);
            }
            if chain {
                c = c.with(TrbCtrl::CHN, 1);
            }
            c
        };
        if normal {
            for (i, s) in req.segments.iter().enumerate() {
                let chain = i + 1 < nseg || last_bounce;
                let mut t = Trb::new(s.addr.0, s.len, TrbType::Normal);
                t.ctrl = flags(chain);
                let slot = self.enq;
                self.write_trb(hal, slot, &t);
                self.enq = next_slot(self.enq);
            }
        }
        if last_bounce {
            let mut t = Trb::new(self.bounce, shape.bounce_len, TrbType::Normal);
            t.ctrl = flags(false);
            let slot = self.enq;
            self.write_trb(hal, slot, &t);
            self.enq = next_slot(self.enq);
        }
        let at = (self.head + self.count) % N;
        self.reqs[at] = Req {
            cookie: req.cookie,
            length: total,
            remaining: 0,
            trbs: ntrbs as u16,
            no_interrupt: req.no_interrupt,
            slot: Slot::Started,
        };
        self.count += 1;
        Ok(())
    }

    fn pop(&mut self) -> Req {
        let r = self.reqs[self.head];
        self.head = (self.head + 1) % N;
        self.count -= 1;
        r
    }

    /// `dwc3_gadget_ep_reclaim_completed_trb()` over the head request's
    /// TRBs: `true` when the event's work is done (IOC/LST/short/bounce).
    fn reclaim_head(&mut self, ev_status: u8) -> bool {
        let mut stop = false;
        while self.reqs[self.head].trbs > 0 {
            let slot = self.deq;
            let t = self.read_trb(slot);
            self.deq = next_slot(self.deq);
            self.reqs[self.head].trbs -= 1;
            // "DWC3 will also avoid clearing HWO bit and SW has to do it
            // manually."
            if t.hwo() {
                self.clear_hwo(slot, &t);
            }
            if t.addr() == self.bounce {
                stop = true;
                break;
            }
            let r = &mut self.reqs[self.head];
            r.remaining = r.remaining.saturating_add(t.length());
            if ev_status & DEPEVT_STATUS_SHORT != 0 && !t.ctrl.is_set(TrbCtrl::CHN) {
                stop = true;
                break;
            }
            if t.ctrl.is_set(TrbCtrl::ISP_IMI) && t.status() == TrbStatus::MissedIsoc {
                stop = true;
                break;
            }
            if t.ctrl.is_set(TrbCtrl::IOC) || t.ctrl.is_set(TrbCtrl::LST) {
                stop = true;
                break;
            }
        }
        stop
    }

    /// `dwc3_gadget_ep_cleanup_completed_requests()`: give back finished
    /// requests in order until the TRB that raised the event.
    fn cleanup_completed<F: FnMut(Completion)>(
        &mut self,
        ev_status: u8,
        status: Status,
        complete: &mut F,
    ) -> u32 {
        let mut n = 0;
        while self.count > 0 && self.reqs[self.head].slot == Slot::Started {
            let stop = self.reclaim_head(ev_status);
            let r = self.reqs[self.head];
            if r.trbs != 0 {
                break;
            }
            let st = if r.no_interrupt {
                // "Use the status of the last TRB of the request."
                let t = self.read_trb(prev_slot(self.deq));
                if t.status() == TrbStatus::MissedIsoc {
                    Status::MissedIsoc
                } else {
                    Status::Ok
                }
            } else {
                status
            };
            self.pop();
            complete(Completion {
                cookie: r.cookie,
                length: r.length,
                actual: r.length.saturating_sub(r.remaining),
                status: st,
            });
            n += 1;
            if stop {
                break;
            }
        }
        n
    }

    /// `dwc3_gadget_ep_skip_trbs()` + giveback for every cancelled request
    /// at the head (`dwc3_gadget_ep_cleanup_cancelled_requests()`).
    fn cleanup_cancelled<F: FnMut(Completion)>(&mut self, complete: &mut F) -> u32 {
        let mut n = 0;
        while self.count > 0 {
            let r = self.reqs[self.head];
            let Slot::Cancelled(st) = r.slot else { break };
            self.skip_head();
            self.pop();
            complete(Completion {
                cookie: r.cookie,
                length: r.length,
                actual: 0,
                status: st,
            });
            n += 1;
        }
        n
    }

    fn skip_head(&mut self) {
        for _ in 0..self.reqs[self.head].trbs {
            let slot = self.deq;
            let t = self.read_trb(slot);
            if t.hwo() {
                self.clear_hwo(slot, &t);
            }
            self.deq = next_slot(self.deq);
        }
        self.reqs[self.head].trbs = 0;
    }

    /// Cancel every request on the ring with `status`; they are given back
    /// when End Transfer completes (`dwc3_gadget_move_cancelled_request()`).
    pub(crate) fn cancel_all(&mut self, status: Status) {
        for i in 0..self.count {
            let at = (self.head + i) % N;
            if self.reqs[at].slot == Slot::Started {
                self.reqs[at].slot = Slot::Cancelled(status);
            }
        }
    }

    /// Is `cookie` on the ring?
    #[must_use]
    pub fn contains(&self, cookie: u32) -> bool {
        (0..self.count).any(|i| self.reqs[(self.head + i) % N].cookie == cookie)
    }

    /// `dwc3_remove_requests()`'s giveback: every request back with
    /// `status`, its TRBs skipped so the ring stays usable (Linux leaves
    /// them for the next enable to reset).
    pub(crate) fn giveback_all<F: FnMut(Completion)>(
        &mut self,
        status: Status,
        complete: &mut F,
    ) -> u32 {
        let mut n = 0;
        while self.count > 0 {
            let r = self.reqs[self.head];
            self.skip_head();
            self.pop();
            let st = match r.slot {
                Slot::Started => status,
                Slot::Cancelled(s) => s,
            };
            complete(Completion {
                cookie: r.cookie,
                length: r.length,
                actual: 0,
                status: st,
            });
            n += 1;
        }
        n
    }

    /// Handle an event for this endpoint (`dwc3_endpoint_interrupt()` for
    /// a non-control endpoint): reap finished requests on XferInProgress /
    /// XferComplete, give back cancelled ones when End Transfer completes.
    /// Finished requests go to `complete`, in order. Sync, no waiting.
    pub fn on_event<F: FnMut(Completion)>(&mut self, ev: &DepEvt, complete: &mut F) -> EpUpdate {
        let mut u = EpUpdate::default();
        if ev.ep != self.number {
            return u;
        }
        if !self.enabled && (!self.started || ev.kind != EpEvent::CmdComplete) {
            return u;
        }
        match ev.kind {
            EpEvent::XferInProgress | EpEvent::XferComplete => {
                if ev.kind == EpEvent::XferComplete {
                    self.started = false;
                    u.stopped = true;
                }
                let status = if ev.status & DEPEVT_STATUS_BUSERR != 0 {
                    Status::ConnReset
                } else if ev.kind == EpEvent::XferInProgress
                    && ev.status & DEPEVT_STATUS_LST != 0
                    && self.kind == EpType::Isochronous
                {
                    Status::MissedIsoc
                } else {
                    Status::Ok
                };
                u.completed = self.cleanup_completed(ev.status, status, complete);
            }
            EpEvent::CmdComplete => {
                if u32::from(ev.command()) != DEPCMD_ENDTRANSFER {
                    return u;
                }
                self.end_pending = false;
                self.started = false;
                self.resource = 0;
                u.stopped = true;
                u.completed = self.cleanup_cancelled(complete);
                if self.pending_clear_stall {
                    self.pending_clear_stall = false;
                    u.clear_stall_due = true;
                }
            }
            EpEvent::XferNotReady | EpEvent::RxTxFifo | EpEvent::Stream | EpEvent::Reserved(_) => {}
        }
        u
    }

    /// Give the ring back.
    pub fn into_buffer(self) -> D {
        self.ring
    }
}
