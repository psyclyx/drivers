//! A non-control endpoint's data path (`gadget.c`: `dwc3_prepare_trbs()`,
//! `dwc3_prepare_one_trb()`, `dwc3_gadget_ep_reclaim_completed_trb()`,
//! `dwc3_gadget_ep_cleanup_completed_requests()`,
//! `dwc3_gadget_ep_cleanup_cancelled_requests()`,
//! `dwc3_endpoint_interrupt()` for endpoints 2 and up): the endpoint's TRB
//! ring in caller memory and its requests, as one value the endpoint's
//! owner keeps. It touches no register: commands (Start, Update and End
//! Transfer, stalls) go through the [`Gadget`](crate::gadget::Gadget),
//! which owns `DEPCMD` and the PHY state Linux guards around it.
//!
//! A request is one or more [`Segment`]s the caller mapped; the endpoint
//! never sees the payload. Each segment becomes a TRB, chained, with an
//! extra TRB into the gadget's bounce buffer for a zero-length packet or an
//! OUT transfer that is not a whole number of packets
//! (`dwc3_needs_extra_trb()`). All of a request's TRBs are written at
//! once; when they do not fit, [`Invalid::RingFull`] asks the caller to
//! retry after completions (Linux parks the request on `pending_list`).
//!
//! Isochronous endpoints put one request per service interval on the ring,
//! its first TRB `ISOCHRONOUS_FIRST` and the rest `ISOCHRONOUS`; they are
//! never started before an XferNotReady tells the frame number
//! ([`EpUpdate::start_isoc`]). Bulk endpoints with streams carry the
//! stream id in every TRB, end a stream's transfer with `LST` on cores
//! without multi-stream transfers, and report NoStream rejections
//! ([`EpUpdate::nostream`]).

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Segment};
use usb::wire::ch9::EndpointDescriptor;

use crate::error::{Invalid, Result};
use crate::wire::cmd::{DEPCMD_ENDTRANSFER, EpType};
use crate::wire::event::{
    DEPEVT_STATUS_BUSERR, DEPEVT_STATUS_MISSED_ISOC, DEPEVT_STATUS_SHORT, DEPEVT_STREAM_NOSTREAM,
    DEPEVT_STREAM_PRIME, DEPEVT_STREAMEVT_FOUND, DepEvt, EpEvent,
};
use crate::wire::isoc;
use crate::wire::trb::{
    LINK_SLOT, RING_BYTES, TRB_SIZE, Trb, TrbCtrl, TrbSize, TrbStatus, TrbType, next_slot,
    prev_slot, trbs_left,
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
    /// Isochronous: the (micro)frame of the interval it was serviced in,
    /// from the controller's write-back, rounded down to the interval
    /// (`request.frame_number`). `None` on other endpoints or when no TRB
    /// of it completed.
    pub frame: Option<u16>,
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
    /// packets with a zero-length packet (not on isochronous endpoints).
    pub zero: bool,
    /// `request.short_not_ok`: an OUT short packet is an error (interrupt
    /// on it, `ISP_IMI`).
    pub short_not_ok: bool,
    /// `request.no_interrupt`: no `IOC` on the last TRB (it completes with
    /// a later one).
    pub no_interrupt: bool,
    /// `request.stream_id`: the bulk stream it belongs to (stream-capable
    /// endpoints only; 1..=65533).
    pub stream_id: u16,
    /// `request.is_last`: the last request of its stream's transfer
    /// (`LST` on cores without multi-stream transfers; nothing is queued
    /// behind it until the transfer completes).
    pub is_last: bool,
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
            stream_id: 0,
            is_last: false,
        }
    }
    /// The same request on bulk stream `stream_id`, `is_last` as given.
    #[must_use]
    pub const fn on_stream(self, stream_id: u16, is_last: bool) -> Self {
        Self {
            stream_id,
            is_last,
            ..self
        }
    }
}

/// Which TRBs a request takes (`dwc3_needs_extra_trb()`,
/// `dwc3_prepare_last_sg()`): one per segment unless it is a zero-length
/// OUT, plus a bounce TRB for a zero-length packet after a whole number of
/// IN packets (`zero`, never on isochronous endpoints), for an OUT
/// transfer that is not a whole number of packets ("MPS OUT transfer
/// alignment"), and as the whole of a zero-length OUT. Pure.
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
    /// The shape of a request of `total` bytes on a bulk or interrupt
    /// endpoint of `mps`.
    #[must_use]
    pub const fn new(dir_in: bool, mps: u16, total: u32, zero: bool) -> Self {
        Self::for_kind(dir_in, false, mps, total, zero)
    }
    /// The shape on any non-control endpoint (`isoc`: isochronous, where
    /// `zero` is ignored).
    #[must_use]
    pub const fn for_kind(dir_in: bool, isoc: bool, mps: u16, total: u32, zero: bool) -> Self {
        let rem = if mps == 0 { 0 } else { total % mps as u32 };
        Self::with_rem(dir_in, isoc, mps, total, rem, zero)
    }
    /// The shape, given the bytes left over after the last whole packet.
    pub(crate) const fn with_rem(
        dir_in: bool,
        isoc: bool,
        mps: u16,
        total: u32,
        rem: u32,
        zero: bool,
    ) -> Self {
        let extra = (total != 0 && zero && rem == 0 && !isoc) || (!dir_in && rem != 0);
        let normal = dir_in || total != 0;
        let bounce = extra || (!dir_in && total == 0);
        Self {
            normal,
            bounce,
            bounce_len: if dir_in || !bounce {
                0
            } else {
                mps as u32 - rem
            },
        }
    }
    /// TRBs for a request of `nseg` segments.
    #[must_use]
    pub const fn trbs(&self, nseg: usize) -> usize {
        (if self.normal { nseg } else { 0 }) + if self.bounce { 1 } else { 0 }
    }
}

/// The control word of one TRB of a request (`dwc3_prepare_one_trb()`),
/// `HWO` included. Pure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TrbFlags {
    /// The endpoint type.
    pub kind: EpType,
    /// An IN endpoint.
    pub dir_in: bool,
    /// The endpoint was configured stream capable.
    pub stream_capable: bool,
    /// The core does multi-stream transfers (`DWC3_MST_CAPABLE`).
    pub mst: bool,
    /// `request.short_not_ok`.
    pub short_not_ok: bool,
    /// `request.no_interrupt`.
    pub no_interrupt: bool,
    /// `request.is_last`.
    pub is_last: bool,
    /// `request.stream_id`.
    pub stream_id: u16,
}

impl TrbFlags {
    /// The control word of the TRB at `node` (0 for the request's first)
    /// with `chain` set when another TRB of the request follows.
    #[must_use]
    pub const fn ctrl(&self, node: usize, chain: bool) -> TrbCtrl {
        let isoc = matches!(self.kind, EpType::Isochronous);
        let kind = if !isoc {
            TrbType::Normal
        } else if node == 0 {
            TrbType::IsochronousFirst
        } else {
            TrbType::Isochronous
        };
        let mut c = TrbCtrl(0).with(TrbCtrl::TRBCTL, kind as u32);
        if isoc && !self.no_interrupt && !chain {
            c = c.with(TrbCtrl::ISP_IMI, 1);
        }
        if !self.dir_in {
            // "Enable Continue on Short Packet when endpoint is not a
            // stream capable".
            if !self.stream_capable {
                c = c.with(TrbCtrl::CSP, 1);
            }
            if self.short_not_ok {
                c = c.with(TrbCtrl::ISP_IMI, 1);
            }
        }
        // "All TRBs setup for MST must set CSP=1 when LST=0".
        if self.stream_capable && self.mst {
            c = c.with(TrbCtrl::CSP, 1);
        }
        if !self.no_interrupt && !chain {
            c = c.with(TrbCtrl::IOC, 1);
        }
        if chain {
            c = c.with(TrbCtrl::CHN, 1);
        } else if self.stream_capable && self.is_last && !self.mst {
            c = c.with(TrbCtrl::LST, 1);
        }
        if matches!(self.kind, EpType::Bulk) && self.stream_capable {
            c = c.with(TrbCtrl::SID_SOFN, self.stream_id as u32);
        }
        c.with(TrbCtrl::HWO, 1)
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
    stream_id: u16,
    is_last: bool,
    frame: Option<u16>,
    slot: Slot,
}

const EMPTY: Req = Req {
    cookie: 0,
    length: 0,
    remaining: 0,
    trbs: 0,
    no_interrupt: false,
    stream_id: 0,
    is_last: false,
    frame: None,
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
    /// The transfer stopped with requests still on the ring (a stream's
    /// transfer completed, or an End Transfer finished while requests
    /// were queued behind it): call
    /// [`Gadget::kick`](crate::gadget::Gadget::kick) to start the next
    /// (Linux kicks from `dwc3_gadget_endpoint_trbs_complete()` and on
    /// `DWC3_EP_DELAY_START`). After a `clear_stall_due`, kick once the
    /// halt is cleared.
    pub restart: bool,
    /// Isochronous XferNotReady with the frame number: call
    /// [`Gadget::start_isoc`](crate::gadget::Gadget::start_isoc)
    /// (`dwc3_gadget_endpoint_transfer_not_ready()`).
    pub start_isoc: bool,
    /// Isochronous: the ring ran dry (or an interval was missed with
    /// nothing behind it): call
    /// [`Gadget::end_transfer`](crate::gadget::Gadget::end_transfer); the
    /// next XferNotReady restarts it.
    pub end_transfer: bool,
    /// The host rejected the stream (NoStream) and this endpoint restarts
    /// streams itself: after [`Timeouts::nostream_restart`](crate::Timeouts)
    /// call [`Gadget::restart_stream`](crate::gadget::Gadget::restart_stream)
    /// (`dwc3_nostream_work()`); a prime meanwhile makes it a no-op.
    pub nostream: bool,
}

/// One bulk, interrupt or isochronous endpoint: its TRB ring (`D`,
/// [`RING_BYTES`], 16-byte aligned), up to `N` requests in flight, and the
/// transfer state (`DWC3_EP_TRANSFER_STARTED`, `END_TRANSFER_PENDING`, the
/// resource index, the isochronous frame number, the stream flags).
#[derive(Debug)]
pub struct Endpoint<D, const N: usize = 32> {
    ring: D,
    desc: EndpointDescriptor,
    number: u8,
    kind: EpType,
    max_packet: u16,
    max_burst: u8,
    mult: u8,
    streams: bool,
    bounce: u64,
    pub(crate) dma_limit: u64,
    enq: u8,
    deq: u8,
    pub(crate) enabled: bool,
    pub(crate) started: bool,
    pub(crate) start_submitted: bool,
    /// The transfer a still-uncollected Start Transfer began has already
    /// ended (XferComplete or End Transfer): collecting it must not mark
    /// the endpoint started again.
    pub(crate) start_superseded: bool,
    pub(crate) update_submitted: bool,
    pub(crate) end_pending: bool,
    pub(crate) flushing: bool,
    pub(crate) pending_clear_stall: bool,
    pub(crate) resource: u8,
    /// `dep->interval`, set at enable for the connection speed.
    pub(crate) interval: u32,
    /// High speed at enable (`PCM1` on isochronous TRBs).
    pub(crate) high_speed: bool,
    /// `dep->stream_capable`.
    pub(crate) stream_capable: bool,
    /// `DWC3_MST_CAPABLE`.
    pub(crate) mst: bool,
    /// `dep->frame_number`.
    pub(crate) frame_number: u32,
    /// `DWC3_EP_PENDING_REQUEST`: XferNotReady came with nothing queued.
    pub(crate) pending_request: bool,
    /// `dep->combo_num` (STAR 9001202023).
    pub(crate) combo: u8,
    /// `dep->start_cmd_status == 0` of the first test.
    pub(crate) test0_ok: bool,
    /// `DWC3_EP_WAIT_TRANSFER_COMPLETE`.
    pub(crate) wait_transfer_complete: bool,
    /// `DWC3_EP_IGNORE_NEXT_NOSTREAM`.
    pub(crate) ignore_next_nostream: bool,
    /// `DWC3_EP_FORCE_RESTART_STREAM`.
    pub(crate) force_restart_stream: bool,
    /// `DWC3_EP_STREAM_PRIMED`.
    pub(crate) stream_primed: bool,
    reqs: [Req; N],
    head: usize,
    count: usize,
}

impl<D: DmaBuffer, const N: usize> Endpoint<D, N> {
    /// An endpoint for `desc` (bulk, interrupt or isochronous) with
    /// `max_burst` (the SuperSpeed companion's `bMaxBurst + 1`, 1
    /// otherwise, with zero accepted for an unspecified burst) over
    /// `ring`. Touches nothing,
    /// [`Gadget::enable`](crate::gadget::Gadget::enable) configures it.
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
        if !crate::wire::hwparams::dma_fits(u64::MAX, ring.bus_addr().0, RING_BYTES as u32) {
            return Err(Invalid::DmaRange.into());
        }
        let max_packet = desc.max_packet_size & 0x7ff;
        if !(1..=1024).contains(&max_packet) || desc.address & 0x70 != 0 || max_burst > 16 {
            return Err(Invalid::EndpointType.into());
        }
        let kind = EpType::from_attributes(desc.attributes);
        if kind == EpType::Control {
            return Err(Invalid::EndpointType.into());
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
            max_packet,
            max_burst: max_burst.max(1),
            mult: isoc::maxp_mult(desc.max_packet_size),
            streams: false,
            bounce: 0,
            dma_limit: u64::MAX,
            enq: 0,
            deq: 0,
            enabled: false,
            started: false,
            start_submitted: false,
            start_superseded: false,
            update_submitted: false,
            end_pending: false,
            flushing: false,
            pending_clear_stall: false,
            resource: 0,
            interval: 0,
            high_speed: false,
            stream_capable: false,
            mst: false,
            frame_number: 0,
            pending_request: false,
            combo: 0,
            test0_ok: false,
            wait_transfer_complete: false,
            ignore_next_nostream: false,
            force_restart_stream: false,
            stream_primed: false,
            reqs: [EMPTY; N],
            head: 0,
            count: 0,
        })
    }

    /// The same endpoint with bulk streams (the SuperSpeed companion's
    /// `bmAttributes` MaxStreams is non-zero: `usb_ss_max_streams()`).
    /// Only bulk endpoints have streams ([`Invalid::EndpointType`]).
    pub fn with_streams(mut self) -> Result<Self> {
        if self.kind != EpType::Bulk {
            return Err(Invalid::EndpointType.into());
        }
        self.streams = true;
        Ok(self)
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
    /// Transactions per microframe (`usb_endpoint_maxp_mult()`, 1..=4).
    #[must_use]
    pub const fn mult(&self) -> u8 {
        self.mult
    }
    /// Were streams asked for ([`with_streams`](Self::with_streams))?
    #[must_use]
    pub const fn has_streams(&self) -> bool {
        self.streams
    }
    /// Is it configured stream capable (`dep->stream_capable`)?
    #[must_use]
    pub const fn is_stream_capable(&self) -> bool {
        self.stream_capable
    }
    /// Has the host primed (or found) the stream (`DWC3_EP_STREAM_PRIMED`)?
    #[must_use]
    pub const fn stream_primed(&self) -> bool {
        self.stream_primed
    }
    /// The service interval in (micro)frames for the connection speed
    /// (`dep->interval`; 0 before enable or without `bInterval`).
    #[must_use]
    pub const fn interval(&self) -> u32 {
        self.interval
    }
    /// The last (micro)frame number an event reported, or the one the
    /// transfer was started for (`dep->frame_number`).
    #[must_use]
    pub const fn frame_number(&self) -> u32 {
        self.frame_number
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
    /// The stream id of the first request on the ring (the Start Transfer
    /// parameter of a stream-capable endpoint).
    #[must_use]
    pub fn head_stream(&self) -> u16 {
        if self.count == 0 {
            0
        } else {
            self.reqs[self.head].stream_id
        }
    }
    /// "if (dep->stream_capable && req->request.is_last &&
    /// !DWC3_MST_CAPABLE(..)) dep->flags |= DWC3_EP_WAIT_TRANSFER_COMPLETE",
    /// after a kick.
    pub(crate) fn mark_stream_wait(&mut self) {
        if self.stream_capable && !self.mst && self.holds_last() {
            self.wait_transfer_complete = true;
        }
    }
    /// Does the ring hold a request marked `is_last`?
    #[must_use]
    pub fn holds_last(&self) -> bool {
        (0..self.count).any(|i| self.reqs[(self.head + i) % N].is_last)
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
    /// the indices and the transfer state. Slot 0 stays a no-op TRB (HWO
    /// clear) for the Start Transfer the gadget issues next on bulk and
    /// interrupt endpoints. [`Gadget::enable`](crate::gadget::Gadget::enable)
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
        self.start_superseded = false;
        self.update_submitted = false;
        self.end_pending = false;
        self.flushing = false;
        self.pending_clear_stall = false;
        self.resource = 0;
        self.frame_number = 0;
        self.pending_request = false;
        self.combo = 0;
        self.test0_ok = false;
        self.wait_transfer_complete = false;
        self.ignore_next_nostream = false;
        self.force_restart_stream = false;
        self.stream_primed = false;
    }

    /// Put a request's TRBs on the ring (`dwc3_prepare_trbs()` for one
    /// request; linear and scatter-gather alike). Each TRB is written with
    /// `HWO` last, after a write fence, and synced for the device. The
    /// controller sees them after [`Gadget::kick`](crate::gadget::Gadget::kick)
    /// (on an isochronous endpoint not yet started, after
    /// [`Gadget::start_isoc`](crate::gadget::Gadget::start_isoc)).
    /// Split payloads larger than `0x00ff_ffff` bytes into segments. The
    /// complete list is checked for 24-bit lengths and DMA reachability
    /// before handing any TRB to the device.
    pub fn queue<B: Barrier + ?Sized>(&mut self, hal: &B, req: &Request<'_>) -> Result<()> {
        if !self.enabled {
            return Err(Invalid::NotEnabled.into());
        }
        if self.flushing {
            return Err(Invalid::CommandBusy(self.number).into());
        }
        let nseg = req.segments.len();
        if nseg == 0 || nseg >= usize::from(LINK_SLOT) {
            return Err(Invalid::Request.into());
        }
        if self.count == N {
            return Err(Invalid::RingFull.into());
        }
        // "Don't prepare beyond a transfer. In DWC_usb32, its transfer
        // burst capability may try to read and use TRBs beyond the active
        // transfer instead of stopping."
        if self.stream_capable && !self.mst && self.holds_last() {
            return Err(Invalid::StreamTransfer.into());
        }
        let mut total = 0u32;
        for s in req.segments {
            if s.len > crate::wire::trb::TRB_SIZE_MASK
                || !crate::wire::hwparams::dma_fits(self.dma_limit, s.addr.0, s.len)
            {
                return Err(Invalid::DmaRange.into());
            }
            // At most 254 segments of at most 24 bits each.
            total += s.len;
        }
        let dir_in = self.is_in();
        let isoc = self.kind == EpType::Isochronous;
        let shape = RequestShape::for_kind(dir_in, isoc, self.max_packet, total, req.zero);
        let (normal, last_bounce) = (shape.normal, shape.bounce);
        let ntrbs = shape.trbs(nseg);
        if self.trbs_left() < ntrbs as u32 {
            return Err(Invalid::RingFull.into());
        }
        let flags = TrbFlags {
            kind: self.kind,
            dir_in,
            stream_capable: self.stream_capable,
            mst: self.mst,
            short_not_ok: req.short_not_ok,
            no_interrupt: req.no_interrupt,
            is_last: req.is_last,
            stream_id: req.stream_id,
        };
        if normal {
            for (i, s) in req.segments.iter().enumerate() {
                let chain = i + 1 < nseg || last_bounce;
                let mut t = Trb::new(s.addr.0, s.len, TrbType::Normal);
                t.ctrl = flags.ctrl(i, chain);
                if i == 0 && isoc && self.high_speed {
                    t.size = t
                        .size
                        .with(TrbSize::PCM1, isoc::hs_pcm1(total, self.max_packet));
                }
                let slot = self.enq;
                self.write_trb(hal, slot, &t);
                self.enq = next_slot(self.enq);
            }
        }
        if last_bounce {
            // Linux prepares the extra TRB as node 1: never ISOC_FIRST.
            let mut t = Trb::new(self.bounce, shape.bounce_len, TrbType::Normal);
            t.ctrl = flags.ctrl(1, false);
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
            stream_id: req.stream_id,
            is_last: req.is_last,
            frame: None,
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
            // "For isochronous transfers, the first TRB in a service
            // interval must have the Isoc-First type. Track and report its
            // interval frame number." Linux tests the TRBCTL bits of
            // ISOCHRONOUS_FIRST, which ISOCHRONOUS shares: every isochronous
            // TRB of the request reports, the last one reclaimed wins.
            if self.kind == EpType::Isochronous
                && matches!(
                    t.kind(),
                    Some(TrbType::IsochronousFirst | TrbType::Isochronous)
                )
            {
                let interval = self.interval.max(1);
                let f = t.ctrl.get(TrbCtrl::SID_SOFN) & !(interval - 1);
                self.reqs[self.head].frame = Some(f as u16);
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
                frame: r.frame,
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
                frame: None,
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

    /// Give back the cancelled requests now (no End Transfer is coming:
    /// the transfer never started).
    pub(crate) fn giveback_cancelled<F: FnMut(Completion)>(&mut self, complete: &mut F) -> u32 {
        self.cleanup_cancelled(complete)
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
                frame: None,
            });
            n += 1;
        }
        n
    }

    /// `dwc3_gadget_endpoint_trbs_complete()` after the reap: what the
    /// owner must do next.
    fn trbs_complete(&self, u: &mut EpUpdate) {
        if self.end_pending {
            return;
        }
        // Isochronous: "list_empty(&dep->started_list) &&
        // (list_empty(&dep->pending_list) || status == -EXDEV)"; every
        // request here is on the ring, so the pending list is empty.
        if self.kind == EpType::Isochronous && self.count == 0 {
            u.end_transfer = true;
        } else if !self.started && self.count > 0 {
            // dwc3_gadget_ep_should_continue(): requests left and the
            // transfer stopped (a stream's LST).
            u.restart = true;
        }
    }

    /// Handle an event for this endpoint (`dwc3_endpoint_interrupt()` for
    /// a non-control endpoint): reap finished requests on XferInProgress /
    /// XferComplete, give back cancelled ones when End Transfer completes,
    /// take the frame number of an isochronous XferNotReady, track stream
    /// priming. Finished requests go to `complete`, in order; what the
    /// owner must do next is in the [`EpUpdate`]. Sync, no waiting.
    pub fn on_event<F: FnMut(Completion)>(&mut self, ev: &DepEvt, complete: &mut F) -> EpUpdate {
        let mut u = EpUpdate::default();
        if ev.ep != self.number || self.flushing {
            return u;
        }
        if !self.enabled && (!self.started || ev.kind != EpEvent::CmdComplete) {
            return u;
        }
        let isoc = self.kind == EpType::Isochronous;
        match ev.kind {
            EpEvent::XferInProgress => {
                // dwc3_gadget_endpoint_transfer_in_progress()
                if isoc {
                    self.frame_number = u32::from(ev.param);
                }
                let mut status = Status::Ok;
                if ev.status & DEPEVT_STATUS_BUSERR != 0 {
                    status = Status::ConnReset;
                }
                if ev.status & DEPEVT_STATUS_MISSED_ISOC != 0 {
                    status = Status::MissedIsoc;
                }
                u.completed = self.cleanup_completed(ev.status, status, complete);
                self.trbs_complete(&mut u);
            }
            EpEvent::XferComplete => {
                // dwc3_gadget_endpoint_transfer_complete()
                self.started = false;
                self.start_superseded = self.start_submitted;
                u.stopped = true;
                let status = if ev.status & DEPEVT_STATUS_BUSERR != 0 {
                    Status::ConnReset
                } else {
                    Status::Ok
                };
                u.completed = self.cleanup_completed(ev.status, status, complete);
                self.trbs_complete(&mut u);
                self.wait_transfer_complete = false;
            }
            EpEvent::XferNotReady => {
                // dwc3_gadget_endpoint_transfer_not_ready(): "generated
                // only once before the endpoint starts", and again after
                // End Transfer; one during End Transfer is ignored.
                if isoc {
                    self.frame_number = u32::from(ev.param);
                    u.start_isoc = !self.end_pending;
                }
            }
            EpEvent::CmdComplete => {
                // dwc3_gadget_endpoint_command_complete()
                if u32::from(ev.command()) != DEPCMD_ENDTRANSFER || !self.end_pending {
                    return u;
                }
                // "The END_TRANSFER command will cause the controller to
                // generate a NoStream Event ... Ignore the next NoStream
                // event."
                if self.stream_capable {
                    self.ignore_next_nostream = true;
                }
                self.end_pending = false;
                self.started = false;
                self.start_superseded = self.start_submitted;
                self.resource = 0;
                u.stopped = true;
                u.completed = self.cleanup_cancelled(complete);
                if self.pending_clear_stall {
                    self.pending_clear_stall = false;
                    u.clear_stall_due = true;
                }
                u.restart = !isoc && self.count > 0;
            }
            EpEvent::Stream => {
                // dwc3_gadget_endpoint_stream_event()
                if ev.status == DEPEVT_STREAMEVT_FOUND || ev.param == DEPEVT_STREAM_PRIME {
                    self.stream_primed = true;
                    self.ignore_next_nostream = false;
                } else if ev.param == DEPEVT_STREAM_NOSTREAM {
                    self.stream_primed = false;
                    u.nostream = self.force_restart_stream;
                }
            }
            EpEvent::RxTxFifo | EpEvent::Reserved(_) => {}
        }
        u
    }

    /// Give the ring back.
    pub fn into_buffer(self) -> D {
        self.ring
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{BusAddr, NopHal};
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn ep(address: u8, attributes: u8, mps: u16) -> Endpoint<HostDma<Vec<u8>>, 8> {
        let desc = EndpointDescriptor {
            address,
            attributes,
            max_packet_size: mps,
            interval: 1,
        };
        let mut e = Endpoint::new(
            HostDma::new(vec![0u8; RING_BYTES], BusAddr(0x10000)),
            desc,
            1,
        )
        .unwrap();
        e.reset_ring(&NopHal::new(), 0x9000);
        e
    }

    fn trb(e: &Endpoint<HostDma<Vec<u8>>, 8>, slot: u8) -> Trb {
        e.read_trb(slot)
    }

    #[test]
    fn high_speed_isochronous_trbs() {
        // 3 x 1024 per microframe.
        let mut e = ep(0x82, 1, 1024 | (2 << 11));
        assert_eq!(e.mult(), 3);
        e.high_speed = true;
        e.interval = 1;
        let hal = NopHal::new();
        let segs = [
            Segment::new(BusAddr(0x20000), 2048),
            Segment::new(BusAddr(0x30000), 1024),
        ];
        e.queue(&hal, &Request::new(&segs, 1)).unwrap();
        let (a, b) = (trb(&e, 0), trb(&e, 1));
        assert_eq!(a.kind(), Some(TrbType::IsochronousFirst));
        assert_eq!(a.size.get(TrbSize::PCM1), 2, "DATA2, DATA1, DATA0");
        assert!(a.ctrl.is_set(TrbCtrl::CHN) && !a.ctrl.is_set(TrbCtrl::IOC));
        assert_eq!(b.kind(), Some(TrbType::Isochronous));
        assert_eq!(b.size.get(TrbSize::PCM1), 0);
        assert!(b.ctrl.is_set(TrbCtrl::IOC) && b.ctrl.is_set(TrbCtrl::ISP_IMI));
        // One packet: DATA0 only.
        let one = [Segment::new(BusAddr(0x40000), 100)];
        e.queue(&hal, &Request::new(&one, 2)).unwrap();
        assert_eq!(trb(&e, 2).size.get(TrbSize::PCM1), 0);
        assert_eq!(trb(&e, 2).kind(), Some(TrbType::IsochronousFirst));
    }

    #[test]
    fn isochronous_reports_the_frame_of_its_interval() {
        let mut e = ep(0x82, 1, 512);
        e.interval = 8;
        e.started = true;
        let hal = NopHal::new();
        let s = [Segment::new(BusAddr(0x20000), 512)];
        e.queue(&hal, &Request::new(&s, 5)).unwrap();
        // The controller's write-back: frame 0x123 in SID_SOFN, HWO clear.
        let mut t = trb(&e, 0);
        t.ctrl = t.ctrl.without(TrbCtrl::HWO).with(TrbCtrl::SID_SOFN, 0x123);
        t.size = TrbSize(0);
        e.ring.write_bytes(0, &t.to_bytes());
        let ev = DepEvt {
            ep: 5,
            kind: EpEvent::XferInProgress,
            status: crate::wire::event::DEPEVT_STATUS_IOC,
            param: 0x123,
        };
        let mut got = Vec::new();
        let u = e.on_event(&ev, &mut |c| got.push(c));
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].frame, Some(0x120), "rounded to the interval");
        assert_eq!(got[0].actual, 512);
        assert!(u.end_transfer, "the ring ran dry");
        assert_eq!(e.frame_number(), 0x123);
    }

    #[test]
    fn stream_trbs_carry_the_id_and_lst() {
        let mut e = ep(0x01, 2, 1024).with_streams().unwrap();
        e.stream_capable = true;
        let hal = NopHal::new();
        let s = [Segment::new(BusAddr(0x20000), 2048)];
        e.queue(&hal, &Request::new(&s, 1).on_stream(42, true))
            .unwrap();
        let t = trb(&e, 0);
        assert_eq!(t.ctrl.get(TrbCtrl::SID_SOFN), 42);
        assert!(t.ctrl.is_set(TrbCtrl::LST));
        assert!(!t.ctrl.is_set(TrbCtrl::CSP), "no CSP on a stream endpoint");
        assert_eq!(e.head_stream(), 42);
        let err = e
            .queue(&hal, &Request::new(&s, 2).on_stream(43, false))
            .unwrap_err();
        assert_eq!(err, Invalid::StreamTransfer.into());
        // With multi-stream transfers: CSP, no LST, and no waiting.
        let mut m = ep(0x01, 2, 1024).with_streams().unwrap();
        m.stream_capable = true;
        m.mst = true;
        m.queue(&hal, &Request::new(&s, 1).on_stream(42, true))
            .unwrap();
        let t = trb(&m, 0);
        assert!(t.ctrl.is_set(TrbCtrl::CSP) && !t.ctrl.is_set(TrbCtrl::LST));
        m.queue(&hal, &Request::new(&s, 2).on_stream(43, false))
            .unwrap();
        assert!(ep(0x81, 3, 64).with_streams().is_err(), "interrupt");
    }

    #[test]
    fn stream_events_track_priming() {
        let mut e = ep(0x01, 2, 1024).with_streams().unwrap();
        e.stream_capable = true;
        e.force_restart_stream = true;
        let ev = |status, param| DepEvt {
            ep: 2,
            kind: EpEvent::Stream,
            status,
            param,
        };
        let mut none = |_| {};
        let u = e.on_event(&ev(DEPEVT_STREAMEVT_FOUND, 7), &mut none);
        assert!(e.stream_primed() && !u.nostream);
        let u = e.on_event(&ev(2, DEPEVT_STREAM_NOSTREAM), &mut none);
        assert!(!e.stream_primed() && u.nostream);
        let u = e.on_event(&ev(0, DEPEVT_STREAM_PRIME), &mut none);
        assert!(e.stream_primed() && !u.nostream);
        e.force_restart_stream = false;
        let u = e.on_event(&ev(2, DEPEVT_STREAM_NOSTREAM), &mut none);
        assert!(
            !u.nostream,
            "TXF_FLUSH_BYPASS IN endpoints restart by themselves"
        );
    }

    proptest! {
        /// The control word follows Linux's rules for every combination.
        #[test]
        fn trb_flags(kind in 1u8..4, dir_in: bool, sc: bool, mst: bool, sno: bool, ni: bool,
                     last: bool, sid: u16, node in 0usize..4, chain: bool) {
            let f = TrbFlags {
                kind: EpType::from_attributes(kind), dir_in, stream_capable: sc, mst,
                short_not_ok: sno, no_interrupt: ni, is_last: last, stream_id: sid,
            };
            let c = f.ctrl(node, chain);
            prop_assert!(c.is_set(TrbCtrl::HWO));
            prop_assert_eq!(c.is_set(TrbCtrl::CHN), chain);
            prop_assert_eq!(c.is_set(TrbCtrl::IOC), !ni && !chain);
            prop_assert_eq!(c.is_set(TrbCtrl::LST), !chain && sc && last && !mst);
            let isoc = f.kind == EpType::Isochronous;
            prop_assert_eq!(
                c.is_set(TrbCtrl::ISP_IMI),
                (isoc && !ni && !chain) || (!dir_in && sno)
            );
        }

        /// On an isochronous endpoint `zero` never adds a TRB.
        #[test]
        fn isoc_shape_ignores_zero(dir_in: bool, mps in 1u16..1025, total in 0u32..100_000) {
            prop_assert_eq!(
                RequestShape::for_kind(dir_in, true, mps, total, true),
                RequestShape::for_kind(dir_in, true, mps, total, false)
            );
        }
    }
}
