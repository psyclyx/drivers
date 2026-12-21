//! The data path: queueing transfers on an endpoint ring and turning
//! Transfer Events back into completions (Linux `xhci_queue_bulk_tx`,
//! `xhci_queue_ctrl_tx`, `handle_tx_event`, `process_bulk_intr_td`,
//! `process_ctrl_td`, `xhci_handle_events`).
//!
//! Everything here is synchronous, `#[inline]`, and never waits. Two
//! values matter:
//!
//! * [`TransferRing`]: one endpoint's ring plus the TDs in flight on it.
//!   Owned by whoever submits to that endpoint. `queue_*` writes TRBs and
//!   hands the TD to the controller; the caller then rings the doorbell
//!   ([`Doorbells::ring`]). `complete` consumes the Transfer Events the
//!   interrupt handler forwards for this endpoint.
//! * [`Interrupter`]: one event ring and its register set. Owned by the
//!   interrupt handler. [`events`](Interrupter::events) yields decoded
//!   [`Event`]s and publishes the dequeue pointer when dropped; the handler
//!   routes them to the owners of the rings they concern.
//!
//! Memory ordering is the driver's job, never the caller's: every TRB write
//! and every doorbell issues the [`Fence::DmaWrite`] Linux's `wmb()` /
//! `writel()` imply, and every event read the `Fence::DmaRead` of its
//! `rmb()`. The caller only implements the fences.
//!
//! Payload never passes through here: only bus addresses.

mod secondary;
pub use secondary::Secondary;

use hw::dma::{BusAddr, DmaBuffer};
use hw::hal::{Barrier, Fence};
use hw::mmio::{Mmio, Window};

use crate::error::{Error, Invalid, Result};
use crate::quirks::Quirks;
use crate::regs::{Doorbell, Erdp, Iman, Imod, InterrupterRegs, doorbell_reg};
use crate::ring::{EventRing, RingIndex, TdStart, TrbRing};
use crate::wire::{
    CompletionCode, DataStage, ErstEntry, Event, EventData, Isoch, NoOp, Normal, NormalFlags,
    SetupPacket, SetupStage, StatusStage, TransferEvent, TransferType, Trb, TrbType, isoch_burst,
    isoch_packets, len_to_boundary, td_size,
};

/// Smallest segment this crate accepts for a transfer ring. Linux uses 256;
/// the TD-fragment alignment argument in [`TransferRing::queue_bulk`]
/// needs at least three non-link TRBs per segment.
pub const MIN_TRBS_PER_SEGMENT: u32 = 4;

/// A bulk or interrupt transfer request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BulkRequest {
    /// Payload bus address.
    pub buffer: BusAddr,
    /// Payload length in bytes (may be 0 for a zero-length packet).
    pub len: u32,
    /// Direction: IN (device to host).
    pub dir_in: bool,
    /// The endpoint's max packet size, for TD Size and fragment alignment.
    pub max_packet: u16,
    /// Caller's cookie, returned in the completion.
    pub token: u32,
    /// Terminate the TD with an Event Data TRB carrying this value instead
    /// of IOC on the last Normal TRB (spec 4.11.5.2). The completion then
    /// reports the TD's total transferred length from the event's EDTLA.
    pub event_data: Option<u64>,
    /// End the transfer with a zero-length packet (Linux `URB_ZERO_PACKET`
    /// with `need_zero_pkt`): a second, one-TRB TD of length 0 with IOC
    /// follows the data, whose last TRB then has no IOC. Both are tracked
    /// as one transfer and complete once. Only for OUT transfers whose
    /// length is a non-zero multiple of `max_packet`; ignored with
    /// `event_data`.
    pub zero_packet: bool,
    /// Interrupter Target for the event.
    pub interrupter: u16,
}

/// An isochronous TD: one service interval's packets (Linux one
/// `urb->iso_frame_desc[]` entry, queued by `xhci_queue_isoc_tx`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsochRequest {
    /// Payload bus address.
    pub buffer: BusAddr,
    /// Payload length in bytes (0 queues one zero-length packet).
    pub len: u32,
    /// Direction: IN (device to host).
    pub dir_in: bool,
    /// The endpoint's max packet size (`usb_endpoint_maxp`, bits 10:0).
    pub max_packet: u16,
    /// SuperSpeed companion `bMaxBurst` (0 below SuperSpeed).
    pub max_burst: u8,
    /// The device runs at SuperSpeed or faster (burst accounting).
    pub superspeed: bool,
    /// Frame ID to run in (spec 4.11.2.5), or `None` for Start Isoch ASAP
    /// (SIA). Linux uses a frame only with HCCPARAMS1.CFC and without
    /// `URB_ISO_ASAP`.
    pub frame: Option<u16>,
    /// Caller's cookie, returned in the completion.
    pub token: u32,
    /// Interrupter Target for the event.
    pub interrupter: u16,
}

/// A control transfer request. The data stage length and direction come
/// from the setup packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlRequest {
    /// The SETUP packet.
    pub setup: SetupPacket,
    /// Data stage buffer (ignored when `setup.length == 0`).
    pub buffer: BusAddr,
    /// Caller's cookie.
    pub token: u32,
    /// Interrupter Target.
    pub interrupter: u16,
}

/// What a completed TD needs done to the endpoint (Linux `finish_td` /
/// `xhci_handle_halted_endpoint`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// Nothing; the endpoint keeps running.
    None,
    /// The endpoint is halted (Stall, Babble, Transaction Error, Split
    /// Transaction Error on a non-isoch endpoint, spec 4.10.2): issue
    /// Reset Endpoint, then Set TR Dequeue Pointer to `dequeue`/`dcs`, then
    /// ring the doorbell if TDs remain. The ring's software dequeue has
    /// already moved there; nothing may be rung before the command runs.
    ResetEndpoint {
        /// New TR Dequeue Pointer.
        dequeue: BusAddr,
        /// Dequeue Cycle State.
        dcs: bool,
    },
}

/// A TD that left the ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TdDone {
    /// The request's token.
    pub token: u32,
    /// Bytes transferred.
    pub transferred: u32,
    /// The final completion code (`ShortPacket` for a short IN transfer;
    /// `Success` with `transferred < requested` is reported as
    /// `ShortPacket`, as Linux does).
    pub code: CompletionCode,
    /// What to do to the endpoint.
    pub recovery: Recovery,
}

/// Outcome of feeding one Transfer Event to [`TransferRing::complete`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Completion {
    /// A TD finished.
    Done(TdDone),
    /// The event was for a stage of a TD that is not finished yet (a
    /// control data stage or an isochronous error before the final TRB).
    /// Its DMA buffer must remain live.
    Partial,
    /// A Stop Endpoint command stopped the endpoint on this TD (code
    /// Stopped / Stopped - Length Invalid / Stopped - Short Packet). The
    /// TD stays queued; `transferred` is what has moved so far. Use
    /// [`TransferRing::cancel`] to remove it or ring the doorbell to resume.
    Stopped {
        /// The request's token.
        token: u32,
        /// Bytes transferred before the stop.
        transferred: u32,
    },
    /// A USB Transaction Error the driver should retry with a Reset
    /// Endpoint (Transfer State Preserve) followed by a doorbell ring
    /// (Linux `EP_SOFT_RESET`). The TD stays queued.
    SoftRetry {
        /// The request's token.
        token: u32,
    },
    /// Isochronous rings only: the event names a TD behind the front one,
    /// so the controller skipped the front TD (a Missed Service Error or
    /// an Isoch overrun; Linux `ep->skip` / `skip_isoc_td`). The front TD
    /// is retired with code `MissedServiceError` and 0 bytes; feed the
    /// *same* event again to reach the TD it names.
    Skipped(TdDone),
    /// An event this ring knows how to ignore: a Success after a Short
    /// Packet for the same TD (`XHCI_SPURIOUS_SUCCESS`), a Stopped event
    /// not pointing into the current TD (the "Force Stopped Event" with the
    /// pointer on the previous TD's last TRB or a link), or a No Op TRB.
    Ignored,
    /// The event does not point into any TD in flight; the controller and
    /// the driver disagree about the ring (Linux: "HC is busted, give up").
    Unmatched,
}

/// Where a cancelled TD left the controller (Linux
/// `xhci_invalidate_cancelled_tds`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CancelAction {
    /// The TD's TRBs were turned into No Ops; the controller had not
    /// reached it. Nothing more to do.
    NoOped,
    /// The controller's dequeue pointer was inside the TD: issue Set TR
    /// Dequeue Pointer to `dequeue`/`dcs` before ringing the doorbell again.
    SetDequeue {
        /// New TR Dequeue Pointer.
        dequeue: BusAddr,
        /// Dequeue Cycle State.
        dcs: bool,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TdKind {
    Bulk,
    /// An isochronous TD: errors never halt the endpoint.
    Isoch {
        fault: Option<CompletionCode>,
    },
    /// A control transfer: `data` is the Data Stage TRB index if any.
    Control {
        data: Option<u32>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Td {
    first: u32,
    last: u32,
    total: u32,
    token: u32,
    kind: TdKind,
    /// Event Data value, when the TD ends with an Event Data TRB.
    event_data: Option<u64>,
    /// Progress at a control data stage or the first isochronous error.
    recorded: Option<u32>,
}

impl Td {
    const EMPTY: Self = Self {
        first: 0,
        last: 0,
        total: 0,
        token: 0,
        kind: TdKind::Bulk,
        event_data: None,
        recorded: None,
    };
}

/// Fixed-capacity FIFO of in-flight TDs.
#[derive(Debug, Clone, Copy)]
struct TdFifo<const N: usize> {
    items: [Td; N],
    head: usize,
    len: usize,
}

impl<const N: usize> TdFifo<N> {
    const fn new() -> Self {
        Self {
            items: [Td::EMPTY; N],
            head: 0,
            len: 0,
        }
    }
    #[inline(always)]
    fn is_full(&self) -> bool {
        self.len == N
    }
    #[inline(always)]
    fn push(&mut self, td: Td) {
        debug_assert!(!self.is_full());
        self.items[(self.head + self.len) % N] = td;
        self.len += 1;
    }
    #[inline(always)]
    fn front(&self) -> Option<&Td> {
        (self.len > 0).then(|| &self.items[self.head])
    }
    #[inline(always)]
    fn front_mut(&mut self) -> Option<&mut Td> {
        (self.len > 0).then(|| &mut self.items[self.head])
    }
    #[inline(always)]
    fn pop(&mut self) -> Option<Td> {
        if self.len == 0 {
            return None;
        }
        let td = self.items[self.head];
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(td)
    }
    #[inline(always)]
    fn get(&self, i: usize) -> &Td {
        &self.items[(self.head + i) % N]
    }
    fn position(&self, pred: impl Fn(&Td) -> bool) -> Option<usize> {
        (0..self.len).find(|&i| pred(self.get(i)))
    }
    /// Remove item `i`, shifting later items down.
    fn remove(&mut self, i: usize) -> Td {
        debug_assert!(i < self.len);
        let td = *self.get(i);
        let mut j = i;
        while j + 1 < self.len {
            let next = *self.get(j + 1);
            let idx = (self.head + j) % N;
            self.items[idx] = next;
            j += 1;
        }
        self.len -= 1;
        td
    }
}

/// One TRB of a planned bulk TD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Chunk {
    addr: u64,
    len: u32,
    more: bool,
}

/// Pure TD planner: splits a buffer into TRB pieces while stepping a copy
/// of the ring index, so that link adjacency (and therefore the fragment
/// alignment rule) is decided exactly as the writer will decide it. Run
/// once dry to count TRBs, then once for real.
#[derive(Debug, Clone)]
struct BulkPlan {
    idx: RingIndex,
    addr: u64,
    enqd: u32,
    total: u32,
    maxp: u32,
    align: bool,
    done: bool,
}

impl BulkPlan {
    #[inline]
    fn new(idx: RingIndex, addr: u64, total: u32, max_packet: u16) -> Self {
        let maxp = u32::from(max_packet).max(1);
        Self {
            idx,
            addr,
            enqd: 0,
            total,
            maxp,
            align: maxp > 1,
            done: false,
        }
    }

    /// Would the first TRB be too short to align before a link it would sit
    /// in front of, with more TRBs to come? Then a No Op pad goes first.
    #[inline]
    fn needs_pad(&self) -> bool {
        let first_len = len_to_boundary(self.addr).min(self.total);
        self.align
            && first_len < self.total
            && first_len < self.maxp
            && self.idx.is_link(self.idx.enqueue() + 1)
    }

    /// Next TRB, or `RingFull` if the ring has no slot for it.
    #[inline]
    fn next(&mut self) -> Option<Result<Chunk>> {
        if self.done {
            return None;
        }
        let mut len = len_to_boundary(self.addr).min(self.total - self.enqd);
        let more = self.enqd + len < self.total;
        if self.align && more && self.idx.is_link(self.idx.enqueue() + 1) {
            // TD fragment rule: bytes before the link must be a multiple of
            // the max packet size (spec 4.11.7.1; Linux xhci_align_td).
            let unalign = (self.enqd + len) % self.maxp;
            if unalign != 0 && len > unalign {
                len -= unalign;
            }
        }
        let more = self.enqd + len < self.total;
        if self.idx.push().is_none() {
            return Some(Err(Error::Invalid(Invalid::RingFull)));
        }
        let chunk = Chunk {
            addr: self.addr,
            len,
            more,
        };
        if more {
            self.addr += u64::from(len);
        }
        self.enqd += len;
        self.done = !more;
        Some(Ok(chunk))
    }
}

/// One endpoint's transfer ring and the TDs in flight on it.
///
/// `N` bounds the number of TDs in flight; a `queue_*` call with `N` TDs
/// outstanding returns `Error::Invalid(Invalid::RingFull)` just like a ring without room.
#[derive(Debug)]
pub struct TransferRing<D, const N: usize = 32> {
    ring: TrbRing<D>,
    tds: TdFifo<N>,
    hci_version: u16,
    quirks: Quirks,
    /// Completion code of the last event this ring processed (Linux
    /// `ring->old_trb_comp_code`), for the spurious-success rule.
    last_code: CompletionCode,
    /// An isochronous ring (set by the first `queue_isoch`): events that
    /// match no TD are ignored and errors never halt.
    isoch: bool,
    /// Consecutive USB Transaction Errors (Linux `ep->err_count`).
    err_count: u32,
    /// Soft retries before a transaction error is given back (0: none).
    soft_retries: u32,
}

impl<D: DmaBuffer, const N: usize> TransferRing<D, N> {
    /// Give the ring memory back (after the endpoint is dropped or the
    /// slot disabled; TDs in flight are forgotten).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.ring.into_buffer()
    }
    /// Build an endpoint ring over `buf` (64-byte aligned, a whole number
    /// of segments of `trbs_per_segment >= 4` TRBs; 256 is Linux's size).
    pub fn new(buf: D, trbs_per_segment: u32, quirks: Quirks, hci_version: u16) -> Result<Self> {
        if trbs_per_segment < MIN_TRBS_PER_SEGMENT {
            return Err(Invalid::RingGeometry { trbs_per_segment }.into());
        }
        Ok(Self {
            ring: TrbRing::new(buf, trbs_per_segment, quirks.chain_links())?,
            tds: TdFifo::new(),
            hci_version,
            quirks,
            last_code: CompletionCode::Invalid,
            isoch: false,
            err_count: 0,
            soft_retries: if quirks.contains(Quirks::NO_SOFT_RETRY) {
                0
            } else {
                crate::ctrl::Retries::LINUX.soft_retry
            },
        })
    }

    /// The same ring retrying a USB Transaction Error `n` times with a
    /// soft Reset Endpoint ([`Completion::SoftRetry`]) before giving the
    /// TD back halted (`Config::retries.soft_retry`; 0 never retries, what
    /// `NO_SOFT_RETRY` hosts get).
    #[must_use]
    pub const fn with_soft_retries(mut self, n: u32) -> Self {
        self.soft_retries = n;
        self
    }

    /// The TR Dequeue Pointer and DCS to put in the endpoint context when
    /// the endpoint is (re)configured: the ring's current enqueue position
    /// (Linux `xhci_endpoint_init` uses the first segment of a fresh ring;
    /// `xhci_copy_ep0_dequeue_into_input_ctx` the enqueue of a used one).
    #[inline]
    #[must_use]
    pub fn dequeue_pointer(&self) -> (BusAddr, bool) {
        (self.ring.enqueue_addr(), self.ring.cycle())
    }
    /// The underlying ring.
    #[inline(always)]
    #[must_use]
    pub fn ring(&self) -> &TrbRing<D> {
        &self.ring
    }
    /// TDs in flight.
    #[inline(always)]
    #[must_use]
    pub fn in_flight(&self) -> usize {
        self.tds.len
    }
    /// Is the TD with `token` in flight on this ring?
    #[inline]
    #[must_use]
    pub fn has_token(&self, token: u32) -> bool {
        self.tds.position(|t| t.token == token).is_some()
    }
    /// The token of the oldest TD in flight, if any.
    #[inline]
    #[must_use]
    pub fn oldest(&self) -> Option<u32> {
        self.tds.front().map(|t| t.token)
    }

    #[inline(always)]
    fn check_payload(&self, buffer: BusAddr, len: u32) -> Result<()> {
        if crate::wire::td::payload_fits(
            buffer.0,
            len,
            !self.quirks.contains(Quirks::NO_64BIT_SUPPORT),
        ) {
            Ok(())
        } else {
            Err(Invalid::TransferRange {
                base: buffer.0,
                len,
            }
            .into())
        }
    }

    #[inline]
    fn td_size(&self, transferred: u32, trb_len: u32, total: u32, maxp: u16, more: bool) -> u8 {
        td_size(
            self.hci_version,
            self.quirks.contains(Quirks::MTK_HOST),
            transferred,
            trb_len,
            total,
            maxp,
            more,
        )
    }

    /// Room check for exactly `trbs` TRBs and one more TD in flight.
    #[inline]
    fn reserve(&self, trbs: u32) -> Result<()> {
        if self.tds.is_full() || self.ring.free() < trbs {
            return Err(Error::Invalid(Invalid::RingFull));
        }
        Ok(())
    }

    /// Push a standalone No Op TRB (not part of any TD) to move the enqueue
    /// past the next link.
    #[inline]
    fn pad_noop<H: Barrier + ?Sized>(&mut self, hal: &H, interrupter: u16) -> Result<()> {
        let noop = NoOp {
            interrupter,
            ..Default::default()
        };
        self.ring.push(hal, noop.encode(false)).map(drop)
    }

    /// Queue a bulk or interrupt TD (Linux `xhci_queue_bulk_tx`).
    ///
    /// The buffer is split into Normal TRBs that never cross a 64 KiB
    /// boundary (spec 4.11.7.1). Where a TD crosses a Link TRB, the bytes
    /// before the link are made a multiple of the max packet size by
    /// shortening the TRB before the link (the "TD fragment" rule, spec
    /// 4.11.7.1; Linux `xhci_align_td`). Linux falls back to a bounce
    /// buffer when the TRB before the link is too short to shorten; that
    /// can only happen to the *first* TRB of a TD on segments of at least
    /// three payload TRBs, so this crate instead pushes one No Op TRB to
    /// start such a TD on the next segment, which needs no copy.
    ///
    /// On IN endpoints every TRB has ISP so a short packet completes the TD
    /// early; the last TRB has IOC (or the TD ends in an Event Data TRB
    /// with IOC when `event_data` is set). The TD is handed to the
    /// controller (fenced) before this returns; the caller then rings the
    /// doorbell with [`Doorbells::ring`].
    #[inline]
    pub fn queue_bulk<H: Barrier + ?Sized>(&mut self, hal: &H, req: &BulkRequest) -> Result<()> {
        if self.tds.is_full() {
            return Err(Error::Invalid(Invalid::RingFull));
        }
        let total = req.len;
        self.check_payload(req.buffer, total)?;
        // Dry run: count TRBs exactly as they will be laid out.
        let mut dry = BulkPlan::new(*self.ring.index(), req.buffer.0, total, req.max_packet);
        let pad = dry.needs_pad();
        if pad && dry.idx.push().is_none() {
            return Err(Error::Invalid(Invalid::RingFull));
        }
        let mut trbs = 0u32;
        while let Some(c) = dry.next() {
            c?;
            trbs += 1;
        }
        if req.event_data.is_some() {
            if dry.idx.push().is_none() {
                return Err(Error::Invalid(Invalid::RingFull));
            }
            trbs += 1;
        }
        let zlp = req.zero_packet && req.event_data.is_none();
        if zlp {
            if dry.idx.push().is_none() {
                return Err(Error::Invalid(Invalid::RingFull));
            }
            trbs += 1;
        }
        if pad {
            self.pad_noop(hal, req.interrupter)?;
        }
        let mut td = self.ring.begin_td(trbs)?;
        let mut plan = BulkPlan::new(*self.ring.index(), req.buffer.0, total, req.max_packet);
        let mut last = 0;
        while let Some(c) = plan.next() {
            let Chunk { addr, len, more } = c?;
            let final_trb = !more && req.event_data.is_none() && !zlp;
            let flags = NormalFlags {
                isp: req.dir_in && req.event_data.is_none(),
                chain: more || req.event_data.is_some(),
                ioc: final_trb,
                ..Default::default()
            };
            let normal = Normal {
                buffer: addr,
                length: len,
                td_size: self.td_size(plan.enqd - len, len, total, req.max_packet, more),
                interrupter: req.interrupter,
                flags,
            };
            last = self.ring.push_td_trb(hal, &mut td, normal.encode(false))?;
        }
        if let Some(data) = req.event_data {
            let ed = EventData {
                data,
                interrupter: req.interrupter,
                ioc: true,
                ..Default::default()
            };
            last = self.ring.push_td_trb(hal, &mut td, ed.encode(false))?;
        }
        if zlp {
            // linux: xhci_queue_bulk_tx(), need_zero_pkt: a second TD of one
            // zero-length Normal TRB with IOC.
            let zero = Normal {
                buffer: 0,
                length: 0,
                td_size: 0,
                interrupter: req.interrupter,
                flags: NormalFlags {
                    ioc: true,
                    ..Default::default()
                },
            };
            last = self.ring.push_td_trb(hal, &mut td, zero.encode(false))?;
        }
        self.finish_td(
            hal,
            &td,
            last,
            total,
            req.token,
            TdKind::Bulk,
            req.event_data,
        );
        Ok(())
    }

    /// Queue an isochronous TD (Linux `xhci_queue_isoc_tx` for one frame
    /// descriptor): an Isoch TRB carrying TBC, TLBPC and the Frame ID or
    /// SIA (spec 4.11.2.3, 6.4.1.3), then chained Normal TRBs for the rest
    /// of the buffer, none crossing a 64 KiB boundary; ISP on every TRB of
    /// an IN TD, IOC on the last. The TD is handed to the controller
    /// (fenced) before this returns; the caller rings the doorbell.
    ///
    /// The ring becomes an isochronous ring: a completion error never
    /// halts it ([`Recovery::None`]), a skipped TD is reported as
    /// [`Completion::Skipped`], and events that match no TD are ignored.
    #[inline]
    pub fn queue_isoch<H: Barrier + ?Sized>(&mut self, hal: &H, req: &IsochRequest) -> Result<()> {
        self.queue_isoch_batch(hal, core::slice::from_ref(req))
    }

    /// Publish a nonempty series of TDs on one isochronous endpoint.
    ///
    /// Each request covers one service interval and produces one completion.
    /// Direction, packet and burst geometry, speed class and interrupter
    /// must agree across all requests.
    /// The caller assigns Frame IDs or SIA, reserves event ring capacity,
    /// keeps all payloads mapped through completion and rings one doorbell.
    /// Validate every payload and reserve every slot before publishing any
    /// part of the batch. Intermediate TDs may block interrupts on 1.0+
    /// hosts, with an interrupt at least every eight TDs and on the last.
    #[inline]
    pub fn queue_isoch_batch<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        requests: &[IsochRequest],
    ) -> Result<()> {
        self.queue_isoch_iter(hal, requests.iter().copied(), 8)
    }

    /// Both callers supply a repeatable mapping of an immutable slice.
    pub(crate) fn queue_isoch_iter<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        requests: impl ExactSizeIterator<Item = IsochRequest> + Clone,
        event_budget: usize,
    ) -> Result<()> {
        let count = requests.len();
        if count == 0 {
            return Err(Invalid::Isoch.into());
        }
        if count > N - self.tds.len {
            return Err(Invalid::RingFull.into());
        }
        let mut trbs = 0u32;
        let mut geometry = None;
        for req in requests.clone() {
            self.check_payload(req.buffer, req.len)?;
            let shape = (
                req.dir_in,
                req.max_packet,
                req.max_burst,
                req.superspeed,
                req.interrupter,
            );
            let packets = isoch_packets(req.len, req.max_packet);
            // The ordinary Isoch TRB encodes at most four bursts.
            // High-speed endpoints have at most three transactions.
            let limit = if req.superspeed {
                4 * (1 + u32::from(req.max_burst))
            } else {
                3
            };
            if !(1..=1024).contains(&req.max_packet)
                || req.max_burst > 15
                || req.interrupter > 1023
                || packets > limit
                || *geometry.get_or_insert(shape) != shape
            {
                return Err(Invalid::Isoch.into());
            }
            trbs = trbs
                .checked_add(crate::wire::count_trbs(req.buffer.0, u64::from(req.len)))
                .ok_or(Invalid::RingFull)?;
        }
        // linux: xhci_queue_isoc_tx withholds the first TRB until the
        // whole URB is ready, including when it crosses the final link.
        let mut batch = self.ring.begin_td(trbs)?;
        self.isoch = true;
        let budget = if self.quirks.contains(Quirks::AVOID_BEI) {
            event_budget.min(8)
        } else {
            event_budget
        };
        for (i, req) in requests.enumerate() {
            let bei = self.hci_version >= 0x100
                && i + 1 < count
                && budget > 1
                && !(i + 1).is_multiple_of(budget);
            self.enqueue_isoch(hal, &mut batch, &req, bei)?;
        }
        self.ring.commit(hal, &batch);
        Ok(())
    }

    fn enqueue_isoch<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        batch: &mut TdStart,
        req: &IsochRequest,
        bei: bool,
    ) -> Result<()> {
        let total = req.len;
        let start = self.ring.index().enqueue();
        let packets = isoch_packets(total, req.max_packet);
        let (tbc, tlbpc) = isoch_burst(self.hci_version, req.superspeed, req.max_burst, packets);
        let mut last = 0;
        let mut done = 0u32;
        let mut first = true;
        for (addr, len) in crate::wire::Chunks::new(req.buffer.0, total, crate::wire::TRB_MAX_LEN) {
            let more = done + len < total;
            let flags = NormalFlags {
                isp: req.dir_in,
                chain: more,
                ioc: !more,
                bei: !more && bei,
                ..Default::default()
            };
            let size = self.td_size(done, len, total, req.max_packet, more);
            let trb = if first {
                Isoch {
                    buffer: addr,
                    length: len,
                    td_size: size,
                    interrupter: req.interrupter,
                    tbc,
                    tlbpc,
                    frame_id: req.frame.unwrap_or(0) & 0x7ff,
                    sia: req.frame.is_none(),
                    flags,
                }
                .encode(false)
            } else {
                Normal {
                    buffer: addr,
                    length: len,
                    td_size: size,
                    interrupter: req.interrupter,
                    flags,
                }
                .encode(false)
            };
            first = false;
            last = self.ring.push_td_trb(hal, batch, trb)?;
            done += len;
        }
        self.tds.push(Td {
            first: start,
            last,
            total,
            token: req.token,
            kind: TdKind::Isoch { fault: None },
            event_data: None,
            recorded: None,
        });
        Ok(())
    }

    /// Queue a control transfer: Setup Stage, optional Data Stage (plus
    /// chained Normal TRBs if the buffer crosses a 64 KiB boundary) and
    /// Status Stage (Linux `xhci_queue_ctrl_tx`; spec 4.11.2.2 and table 7
    /// for the Status Stage direction).
    ///
    /// `superspeed` enables the `XHCI_ETRON_HOST` No Op insertion for SS
    /// devices. The Setup Stage's Transfer Type is set on 1.0+ hosts and
    /// MediaTek hosts.
    #[inline]
    pub fn queue_control<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        req: &ControlRequest,
        superspeed: bool,
    ) -> Result<()> {
        let len = u32::from(req.setup.length);
        self.check_payload(req.buffer, len)?;
        let dir_in = req.setup.is_in();
        let data_trbs = if len == 0 {
            0
        } else {
            crate::wire::count_trbs(req.buffer.0, u64::from(len))
        };
        let etron_pad = self.quirks.contains(Quirks::ETRON_HOST)
            && superspeed
            && self.ring.index().is_link(self.ring.index().enqueue() + 1);
        self.reserve(2 + data_trbs + u32::from(etron_pad))?;
        if etron_pad {
            // Keep the Setup and Data Stage TRBs in one segment.
            self.pad_noop(hal, req.interrupter)?;
        }

        let mut td = self.ring.begin_td(2 + data_trbs)?;
        let trt = if self.hci_version >= 0x100 || self.quirks.contains(Quirks::MTK_HOST) {
            TransferType::for_request(req.setup.length, dir_in)
        } else {
            TransferType::NoData
        };
        let setup = SetupStage {
            setup: req.setup,
            interrupter: req.interrupter,
            trt,
            ioc: false,
        };
        self.ring.push_td_trb(hal, &mut td, setup.encode(false))?;

        let mut data_idx = None;
        if len > 0 {
            let mut addr = req.buffer.0;
            let mut enqd = 0u32;
            let mut first = true;
            while enqd < len {
                let trb_len = len_to_boundary(addr).min(len - enqd);
                let more = enqd + trb_len < len;
                let td_size = self.td_size(enqd, trb_len, len, 0, more);
                let flags = NormalFlags {
                    isp: dir_in,
                    chain: more,
                    ..Default::default()
                };
                let trb = if first {
                    DataStage {
                        buffer: addr,
                        length: trb_len,
                        td_size,
                        interrupter: req.interrupter,
                        dir_in,
                        flags,
                    }
                    .encode(false)
                } else {
                    Normal {
                        buffer: addr,
                        length: trb_len,
                        td_size,
                        interrupter: req.interrupter,
                        flags,
                    }
                    .encode(false)
                };
                let idx = self.ring.push_td_trb(hal, &mut td, trb)?;
                if first {
                    data_idx = Some(idx);
                    first = false;
                }
                if more {
                    addr += u64::from(trb_len);
                }
                enqd += trb_len;
            }
        }

        let status = StatusStage {
            interrupter: req.interrupter,
            // IN status after an OUT or absent data stage; OUT after IN data.
            dir_in: !(len > 0 && dir_in),
            ioc: true,
            ..Default::default()
        };
        let last = self.ring.push_td_trb(hal, &mut td, status.encode(false))?;
        self.finish_td(
            hal,
            &td,
            last,
            len,
            req.token,
            TdKind::Control { data: data_idx },
            None,
        );
        Ok(())
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn finish_td<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        td: &TdStart,
        last: u32,
        total: u32,
        token: u32,
        kind: TdKind,
        event_data: Option<u64>,
    ) {
        self.ring.commit(hal, td);
        self.tds.push(Td {
            first: td.first,
            last,
            total,
            token,
            kind,
            event_data,
            recorded: None,
        });
    }

    /// Is ring index `i` inside TD `td` (walking forward from `first` to
    /// `last` with wrap)?
    #[inline]
    fn td_contains(&self, td: &Td, i: u32) -> bool {
        let total = self.ring.index().total();
        let span = (td.last + total - td.first) % total;
        let off = (i + total - td.first) % total;
        off <= span
    }

    /// Sum of the TRB Transfer Lengths of `td`'s TRBs before index `stop`
    /// (Linux `sum_trb_lengths`): the bytes moved by TRBs that completed
    /// before the one the event names.
    fn sum_lengths_before(&self, td: &Td, stop: u32) -> u32 {
        let idx = self.ring.index();
        let mut i = td.first;
        let mut sum = 0u32;
        let mut guard = 0u32;
        while i != stop && guard <= idx.total() {
            let t = self.ring.read_trb(i);
            if !t.is_link()
                && !t.is_noop()
                && !matches!(
                    t.trb_type(),
                    Some(TrbType::EventData | TrbType::SetupStage | TrbType::StatusStage)
                )
            {
                sum = sum.saturating_add(t.transfer_length());
            }
            i = idx.next(i);
            guard += 1;
        }
        sum
    }

    /// The dequeue pointer the controller should be moved to once the TD at
    /// the front is gone: the next TD's first TRB, or the enqueue position.
    #[inline]
    fn next_dequeue_after_front(&self) -> (u32, BusAddr, bool) {
        if self.tds.len > 1 {
            let next = self.tds.get(1);
            let trb = self.ring.read_trb(next.first);
            (next.first, self.ring.addr_of(next.first), trb.cycle())
        } else {
            (
                self.ring.index().enqueue(),
                self.ring.enqueue_addr(),
                self.ring.cycle(),
            )
        }
    }

    /// Does `code` leave the endpoint halted (Linux
    /// `xhci_halted_host_endpoint`)? This crate has no isoch rings, so
    /// Babble, Transaction and Split Transaction errors always halt. A 0.95
    /// host's babbling control endpoint may not actually halt; we treat it
    /// as halted and let the Reset Endpoint fail harmlessly (Linux ignores
    /// that completion code too).
    #[inline]
    const fn halts(code: CompletionCode) -> bool {
        matches!(
            code,
            CompletionCode::StallError
                | CompletionCode::BabbleDetectedError
                | CompletionCode::UsbTransactionError
                | CompletionCode::SplitTransactionError
        )
    }

    /// Feed a Transfer Event for this endpoint (Linux `handle_tx_event`).
    ///
    /// Must be called in event order. The caller has already checked the
    /// event's slot and endpoint IDs select this ring.
    #[inline]
    pub fn complete(&mut self, ev: &TransferEvent) -> Completion {
        let mut code = ev.code;
        // Success with untransferred bytes is a short packet (Linux
        // handle_tx_event: COMP_SUCCESS with EVENT_TRB_LEN != 0).
        if code == CompletionCode::Success && ev.residual != 0 && !ev.event_data {
            code = CompletionCode::ShortPacket;
        }

        // linux: handle_tx_event. An xrun may name a later TD queued
        // after the ring ran dry. It never proves that an earlier TD is
        // finished. This isochronous producer never emits Event Data.
        if matches!(
            code,
            CompletionCode::RingOverrun | CompletionCode::RingUnderrun
        ) || self.isoch && ev.event_data
        {
            return Completion::Ignored;
        }
        let Some(front) = self.tds.front().copied() else {
            // Nothing queued: a stopped endpoint's extra event, a spurious
            // success, or a ring over/underrun is harmless.
            return if code.is_stopped() || self.spurious(code) {
                Completion::Ignored
            } else if self.isoch {
                // A late or pointer-less isochronous event: nothing to do.
                Completion::Ignored
            } else if Self::halts(code) {
                // Halted with nothing in flight (Linux check_endpoint_halted).
                let (_, dequeue, dcs) = self.next_dequeue_after_front();
                Completion::Done(TdDone {
                    token: 0,
                    transferred: 0,
                    code,
                    recovery: Recovery::ResetEndpoint { dequeue, dcs },
                })
            } else {
                Completion::Unmatched
            };
        };

        // Locate the TRB the event names inside the front TD.
        let trb_idx = if ev.event_data {
            if front.event_data == Some(ev.trb_pointer) {
                Some(front.last)
            } else {
                None
            }
        } else {
            self.ring
                .index_of(BusAddr(ev.trb_pointer))
                .filter(|&i| self.td_contains(&front, i))
        };

        let Some(trb_idx) = trb_idx else {
            // Not in the front TD.
            if code.is_stopped() {
                // Force Stopped Event with the pointer on the previous TD or a
                // link: the Stop Endpoint completion handles it.
                return Completion::Ignored;
            }
            if self.isoch {
                return self.skip_isoch(ev);
            }
            if self.spurious(code) {
                self.last_code = CompletionCode::Invalid;
                return Completion::Ignored;
            }
            return Completion::Unmatched;
        };
        self.last_code = code;

        let ep_trb = self.ring.read_trb(trb_idx);
        if ep_trb.is_noop() || ep_trb.is_link() {
            // A cancelled TRB completing; only a halt matters.
            return Completion::Ignored;
        }
        let ep_trb_len = ep_trb.transfer_length();

        // Stopped: the TD stays, report progress.
        if code.is_stopped() {
            let transferred = match code {
                CompletionCode::StoppedShortPacket => ev.residual,
                CompletionCode::StoppedLengthInvalid => self.sum_lengths_before(&front, trb_idx),
                _ => match front.kind {
                    TdKind::Control { .. } if ep_trb.trb_type() == Some(TrbType::SetupStage) => 0,
                    TdKind::Control { .. } if ep_trb.trb_type() == Some(TrbType::StatusStage) => {
                        front.recorded.unwrap_or(front.total)
                    }
                    _ => self
                        .sum_lengths_before(&front, trb_idx)
                        .saturating_add(ep_trb_len.saturating_sub(ev.residual)),
                },
            };
            return Completion::Stopped {
                token: front.token,
                transferred: match front.kind {
                    TdKind::Isoch { .. } => front.recorded.unwrap_or(transferred),
                    _ => transferred,
                }
                .min(front.total),
            };
        }

        // Soft retry on transaction errors (Linux process_bulk_intr_td).
        if code == CompletionCode::UsbTransactionError
            && matches!(front.kind, TdKind::Bulk)
            && self.soft_retries > 0
        {
            self.err_count += 1;
            if self.err_count <= self.soft_retries {
                return Completion::SoftRetry { token: front.token };
            }
        }

        // Work out the transferred length.
        let transferred = match front.kind {
            TdKind::Isoch { fault } => {
                // linux: process_isoc_td, xHCI 4.9.1. A transaction error
                // can interrupt a chained TD while the controller still
                // owns later fragments. Preserve the first error and byte
                // count until the final event proves ownership returned.
                let progress = self
                    .sum_lengths_before(&front, trb_idx)
                    .saturating_add(ep_trb_len.saturating_sub(ev.residual))
                    .min(front.total);
                if trb_idx != front.last
                    && (fault.is_some()
                        || matches!(
                            code,
                            CompletionCode::BabbleDetectedError
                                | CompletionCode::IsochBufferOverrun
                                | CompletionCode::MissedServiceError
                                | CompletionCode::UsbTransactionError
                        ))
                {
                    if let Some(td) = self.tds.front_mut() {
                        td.recorded = Some(front.recorded.unwrap_or(progress));
                        td.kind = TdKind::Isoch {
                            fault: Some(fault.unwrap_or(code)),
                        };
                    }
                    return Completion::Partial;
                }
                code = fault.unwrap_or(code);
                self.last_code = code;
                front.recorded.unwrap_or(progress)
            }
            TdKind::Bulk => {
                if ev.event_data {
                    ev.residual // EDTLA
                } else if trb_idx == front.last {
                    front.total.saturating_sub(ev.residual)
                } else {
                    self.sum_lengths_before(&front, trb_idx)
                        .saturating_add(ep_trb_len.saturating_sub(ev.residual))
                }
            }
            TdKind::Control { data } => {
                let stage = ep_trb.trb_type();
                let on_data = Some(trb_idx) == data
                    || (stage == Some(TrbType::Normal) && trb_idx != front.last);
                if on_data {
                    let actual = self
                        .sum_lengths_before(&front, trb_idx)
                        .saturating_add(ep_trb_len.saturating_sub(ev.residual));
                    if code == CompletionCode::ShortPacket || code == CompletionCode::Success {
                        // Data stage done early (short); wait for the status stage.
                        if let Some(f) = self.tds.front_mut() {
                            f.recorded = Some(actual);
                        }
                        return Completion::Partial;
                    }
                    actual
                } else if stage == Some(TrbType::SetupStage) {
                    0
                } else {
                    // Status stage.
                    front.recorded.unwrap_or(front.total)
                }
            }
        };
        let transferred = transferred.min(front.total);

        if matches!(code, CompletionCode::Success | CompletionCode::ShortPacket) {
            self.err_count = 0;
        }

        // The TD is done: retire it.
        let recovery = if Self::halts(code) && !matches!(front.kind, TdKind::Isoch { .. }) {
            let (idx, dequeue, dcs) = self.next_dequeue_after_front();
            self.tds.pop();
            let _ = self.ring.set_dequeue(idx);
            Recovery::ResetEndpoint { dequeue, dcs }
        } else {
            self.tds.pop();
            let _ = self.ring.retire_through(front.last);
            Recovery::None
        };
        let code = if code == CompletionCode::Success && transferred < front.total {
            CompletionCode::ShortPacket
        } else {
            code
        };
        Completion::Done(TdDone {
            token: front.token,
            transferred,
            code,
            recovery,
        })
    }

    /// Linux `xhci_spurious_success_tx_event`: a Success for the IOC TRB of
    /// a TD already completed by a Short Packet event.
    #[inline]
    fn spurious(&self, code: CompletionCode) -> bool {
        matches!(code, CompletionCode::Success | CompletionCode::ShortPacket)
            && self.last_code == CompletionCode::ShortPacket
            && self.quirks.contains(Quirks::SPURIOUS_SUCCESS)
    }

    /// An isochronous event outside the front TD (Linux `handle_tx_event`
    /// with `ep->skip`): if it names a later TD, the front one was missed
    /// and is retired as [`Completion::Skipped`]; an event naming no TD (no
    /// TRB pointer, or a TD already retired after an error mid-TD) is
    /// ignored.
    fn skip_isoch(&mut self, ev: &TransferEvent) -> Completion {
        let Some(i) = self.ring.index_of(BusAddr(ev.trb_pointer)) else {
            return Completion::Ignored;
        };
        let trb = self.ring.read_trb(i);
        if trb.is_noop() || trb.is_link() {
            return Completion::Ignored;
        }
        let later = (1..self.tds.len).any(|k| self.td_contains(self.tds.get(k), i));
        if !later {
            return Completion::Ignored;
        }
        let Some(front) = self.tds.pop() else {
            return Completion::Ignored;
        };
        let _ = self.ring.retire_through(front.last);
        Completion::Skipped(TdDone {
            token: front.token,
            transferred: front.recorded.unwrap_or(0),
            code: match front.kind {
                TdKind::Isoch { fault: Some(error) } => error,
                _ => CompletionCode::MissedServiceError,
            },
            recovery: Recovery::None,
        })
    }

    /// The ring's memory, for reusing an idle ring's buffer as something
    /// else (a Stream Context Array). [`reset`](Self::reset) the ring
    /// before queueing on it again.
    #[inline]
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }

    /// Inspect the current stop position without giving the payload
    /// back. The HCD waits for Set TR Dequeue before retiring a TD on
    /// which the controller stopped, so a rejected command can be retried.
    pub(crate) fn cancel_plan(
        &self,
        token: u32,
        hw_dequeue: BusAddr,
    ) -> Option<(usize, CancelAction)> {
        let pos = self.tds.position(|t| t.token == token)?;
        let td = self.tds.get(pos);
        let on_td = self
            .ring
            .index_of(hw_dequeue)
            .is_some_and(|i| self.td_contains(td, i));
        let action = if on_td {
            let (dequeue, dcs) = if pos + 1 < self.tds.len {
                let next = self.tds.get(pos + 1).first;
                (self.ring.addr_of(next), self.ring.read_trb(next).cycle())
            } else {
                self.dequeue_pointer()
            };
            CancelAction::SetDequeue { dequeue, dcs }
        } else {
            CancelAction::NoOped
        };
        Some((pos, action))
    }

    /// Cancel the TD with `token` on a stopped endpoint (after Stop
    /// Endpoint completed; Linux `xhci_invalidate_cancelled_tds`).
    ///
    /// `hw_dequeue` is the controller's TR Dequeue Pointer, from the
    /// endpoint context or a `Completion::Stopped` event. If it lies inside
    /// the TD the caller must issue Set TR Dequeue Pointer as returned;
    /// otherwise the TD's TRBs become No Ops in place. `None` if no TD has
    /// that token.
    pub fn cancel<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        token: u32,
        hw_dequeue: BusAddr,
    ) -> Option<CancelAction> {
        let (pos, action) = self.cancel_plan(token, hw_dequeue)?;
        let td = *self.tds.get(pos);
        // No Op every TRB of the TD (Linux td_to_noop).
        let mut i = td.first;
        loop {
            self.ring.to_noop(hal, i, TrbType::NoOp);
            if i == td.last {
                break;
            }
            i = self.ring.index().next(i);
        }
        self.tds.remove(pos);
        if pos == 0 || matches!(action, CancelAction::SetDequeue { .. }) {
            let idx = if pos < self.tds.len {
                self.tds.get(pos).first
            } else {
                self.ring.index().enqueue()
            };
            let _ = self.ring.set_dequeue(idx);
        }
        Some(action)
    }

    /// Drop every in-flight TD without touching the ring memory, after the
    /// endpoint was disabled, the slot reset or the controller halted
    /// (Linux `xhci_kill_ring_urbs`). Returns the number dropped.
    pub fn abandon_all(&mut self) -> usize {
        let n = self.tds.len;
        self.tds = TdFifo::new();
        let enq = self.ring.index().enqueue();
        let _ = self.ring.set_dequeue(enq);
        self.err_count = 0;
        self.last_code = CompletionCode::Invalid;
        n
    }

    /// Prepare an idle ring for a new endpoint at the current enqueue
    /// position. Keep all cycle bits and links as seen by the hardware.
    #[cfg(feature = "usb")]
    pub(crate) fn reconfigured(&mut self) {
        debug_assert_eq!(self.in_flight(), 0);
        self.abandon_all();
        self.isoch = false;
    }

    /// Reset the ring to empty (fresh links, cycle 1), for an endpoint that
    /// is being reconfigured from scratch.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.tds = TdFifo::new();
        self.err_count = 0;
        self.last_code = CompletionCode::Invalid;
        self.isoch = false;
    }
}

/// The doorbell array: the one register block the data path writes.
///
/// `M` is a cheap handle on the BAR (a reference, or a `Copy` descriptor
/// such as hal-baremetal's `VolatileMmio`); the window base is DBOFF.
#[derive(Debug, Clone, Copy)]
pub struct Doorbells<M> {
    regs: Window<M>,
}

impl<M: Mmio> Doorbells<M> {
    /// Over `bar`, with the doorbell array at `db_base` (`Capabilities::db_base`).
    #[inline]
    #[must_use]
    pub const fn new(bar: M, db_base: usize) -> Self {
        Self {
            regs: Window::new(bar, db_base),
        }
    }

    /// Ring endpoint `dci` of `slot` with `stream_id`: [`Fence::DmaWrite`],
    /// then one 32-bit store (Linux `xhci_ring_ep_doorbell`,
    /// `DB_VALUE(ep_index, stream)` where `ep_index + 1 == dci`; the fence
    /// is the one `writel()` implies on weakly ordered hosts).
    #[inline(always)]
    pub fn ring<H: Barrier + ?Sized>(&self, hal: &H, slot: u8, dci: u8, stream_id: u16) {
        hal.fence(Fence::DmaWrite);
        self.regs
            .write(doorbell_reg(slot), Doorbell::endpoint(dci, stream_id));
    }

    /// Ring the command ring (Linux `xhci_ring_cmd_db`, `DB_VALUE_HOST`):
    /// fence, then one 32-bit store.
    #[inline(always)]
    pub fn ring_command<H: Barrier + ?Sized>(&self, hal: &H) {
        hal.fence(Fence::DmaWrite);
        self.regs.write(doorbell_reg(0), Doorbell::HOST);
    }

    /// Read a doorbell back (flushes posted writes; Linux reads the
    /// doorbell after writing it).
    #[inline(always)]
    pub fn flush(&self, slot: u8) {
        let _ = self.regs.read(doorbell_reg(slot));
    }
}

/// Acknowledge the sampled pending bit and flush the posted W1C.
/// A new interrupt can set IP before the readback. Never write an
/// all-ones sample back to IMAN after a function disappears.
pub(crate) fn clear_pending<M: Mmio>(regs: &Window<M>) -> bool {
    let pending = regs.read(InterrupterRegs::IMAN);
    if pending.0 == u32::MAX {
        return false;
    }
    if pending.is_set(Iman::IP) {
        regs.write(InterrupterRegs::IMAN, pending);
        return regs.read(InterrupterRegs::IMAN).0 != u32::MAX;
    }
    true
}

/// An interrupter: its register set and its event ring, owned by the
/// interrupt handler (Linux `struct xhci_interrupter`).
#[derive(Debug)]
pub struct Interrupter<M, D> {
    regs: Window<M>,
    ring: EventRing<D>,
    erst: D,
    nec_host: bool,
    /// Events handled since the last ERDP write.
    since_erdp: u32,
    /// With MSI/MSI-X, IMAN.IP clears itself (Linux `ir->ip_autoclear`).
    pub ip_autoclear: bool,
    /// A failed status or posted-write readback quarantines this ring.
    removed: bool,
}

/// After this many events in one pass the dequeue pointer is published so
/// the controller does not report Event Ring Full (Linux
/// `TRBS_PER_SEGMENT / 2`).
pub const ERDP_UPDATE_INTERVAL: u32 = 128;

impl<M: Mmio, D: DmaBuffer> Interrupter<M, D> {
    /// Give the memory back: the event ring's and the ERST's (after the
    /// controller is halted).
    #[must_use]
    pub fn into_buffers(self) -> (D, D) {
        (self.ring.into_buffer(), self.erst)
    }
    /// Build interrupter `n`'s state. `regs` is the interrupter register
    /// set window (`Controller::interrupter_window`); `ring` the event ring;
    /// `erst` a 64-byte aligned buffer of at least `16 * segments` bytes for
    /// the Event Ring Segment Table, which is filled in here (Linux
    /// `xhci_alloc_erst`).
    pub fn new(regs: Window<M>, ring: EventRing<D>, mut erst: D, quirks: Quirks) -> Result<Self> {
        let n = ring.segments() as usize;
        crate::mem::check_buffer(&erst, n * ErstEntry::SIZE)?;
        erst.zero(0, erst.len());
        for (i, e) in ring.erst_entries().enumerate() {
            erst.write_bytes(i * ErstEntry::SIZE, &e.to_bytes());
        }
        erst.sync_for_device(0, erst.len());
        Ok(Self {
            regs,
            ring,
            erst,
            nec_host: quirks.contains(Quirks::NEC_HOST),
            since_erdp: 0,
            ip_autoclear: false,
            removed: false,
        })
    }

    /// Program ERSTSZ, ERSTBA and ERDP (Linux `xhci_add_interrupter` +
    /// `xhci_set_hc_event_deq`). Called with the controller halted.
    /// `write_hi_lo` is `XHCI_WRITE_64_HI_LO`. Issues [`Fence::DmaWrite`]
    /// first: the ERST and the zeroed event ring must be visible before
    /// ERSTBA is (Linux: `writel()`'s barrier).
    pub fn program<B: Barrier + ?Sized>(&self, hal: &B, write_hi_lo: bool) {
        hal.fence(Fence::DmaWrite);
        let size = self.regs.read(InterrupterRegs::ERSTSZ) & !InterrupterRegs::ERSTSZ_MASK;
        self.regs
            .write(InterrupterRegs::ERSTSZ, size | self.ring.segments());
        let base = self.regs.read(InterrupterRegs::ERSTBA) & !InterrupterRegs::ERSTBA_MASK;
        let base = base | (self.erst.bus_addr().0 & InterrupterRegs::ERSTBA_MASK);
        if write_hi_lo {
            let off = InterrupterRegs::ERSTBA.offset;
            self.regs.write32(off + 4, (base >> 32) as u32);
            self.regs.write32(off, base as u32);
        } else {
            self.regs.write(InterrupterRegs::ERSTBA, base);
        }
        // Dequeue pointer without touching EHB (RW1C).
        self.regs.write(
            InterrupterRegs::ERDP,
            Erdp(self.ring.dequeue_addr().0 & Erdp::PTR_MASK),
        );
    }

    /// Set the moderation interval in nanoseconds (Linux
    /// `xhci_set_interrupter_moderation`; the register counts 250 ns).
    pub fn set_moderation(&self, interval_ns: u32) {
        let imodi = (interval_ns / 250).min(0xffff);
        self.regs
            .modify(InterrupterRegs::IMOD, |v| v.with(Imod::IMODI, imodi));
    }

    fn delivery(&self, enable: bool) -> Iman {
        let iman = self.regs.read(InterrupterRegs::IMAN);
        if iman.0 == u32::MAX {
            return iman;
        }
        // linux: xhci_enable_interrupter, xhci_disable_interrupter.
        // IP is W1C. Preserve it across a mask change.
        self.regs.write(
            InterrupterRegs::IMAN,
            iman.without(Iman::IP).with(Iman::IE, u32::from(enable)),
        );
        self.regs.read(InterrupterRegs::IMAN)
    }

    /// Set the interrupt mask, preserving pending events. A failed
    /// posted-write readback reports removal or a rejected mask change.
    pub fn set_enabled(&self, enable: bool) -> Result<()> {
        let readback = self.delivery(enable);
        if readback.0 == u32::MAX {
            return Err(Error::Gone);
        }
        if readback.is_set(Iman::IE) != enable {
            return Err(crate::Fault::Protocol.into());
        }
        Ok(())
    }

    /// Enable interrupts and flush the write. To check for removal
    /// or a rejected mask change use [`Self::set_enabled`].
    pub fn enable(&self) {
        self.delivery(true);
    }

    /// Disable interrupts and flush the write. To check for removal
    /// or a rejected mask change use [`Self::set_enabled`].
    pub fn disable(&self) {
        self.delivery(false);
    }

    /// A service pass saw an all-ones IMAN or ERDP. No more events
    /// are consumed or acknowledged until [`Self::reset`].
    #[must_use]
    pub const fn removed(&self) -> bool {
        self.removed
    }

    pub(crate) fn mark_removed(&mut self) {
        self.removed = true;
    }

    /// The event ring.
    #[inline(always)]
    #[must_use]
    pub fn ring(&self) -> &EventRing<D> {
        &self.ring
    }
    /// The event ring, mutably (a device model in a test or bench writes
    /// events into its buffer).
    #[inline(always)]
    pub fn ring_mut(&mut self) -> &mut EventRing<D> {
        &mut self.ring
    }

    /// Start an interrupt service pass: acknowledge IMAN.IP (write 1) unless
    /// the vector auto-clears it (Linux `xhci_clear_interrupt_pending`).
    /// Prefer [`events`](Self::events), which brackets a pass for you.
    #[inline]
    pub fn begin(&mut self) {
        self.since_erdp = 0;
        if !self.removed && !self.ip_autoclear && !clear_pending(&self.regs) {
            self.mark_removed();
        }
    }

    /// The next event the controller has written, decoded, or `None`.
    ///
    /// One load and a compare when the ring is empty. Every
    /// [`ERDP_UPDATE_INTERVAL`] events the dequeue pointer is published
    /// without clearing EHB (Linux `xhci_handle_events`). Undecodable TRBs
    /// are skipped (Linux warns "unknown event type" and moves on).
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Event> {
        let ev = self.peek_event(hal)?;
        self.consume();
        Some(ev)
    }

    /// The next event without consuming it: the same event comes back
    /// until [`consume`](Self::consume) (undecodable TRBs on the way are
    /// consumed and skipped). What a consumer with bounded room uses to
    /// leave an event on the ring until it can take it.
    #[inline]
    pub fn peek_event<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Event> {
        loop {
            if self.removed || !self.ring.has_event() {
                return None;
            }
            // Order the cycle-bit load before the rest of the TRB (Linux rmb()).
            hal.fence(Fence::DmaRead);
            let trb = self.ring.read_dequeue();
            if let Some(ev) = Event::decode(&trb, self.nec_host) {
                return Some(ev);
            }
            self.consume();
        }
    }

    /// Consume the event at the dequeue slot (the one
    /// [`peek_event`](Self::peek_event) returned).
    #[inline]
    pub fn consume(&mut self) {
        if self.removed {
            return;
        }
        self.ring.advance();
        self.since_erdp += 1;
        if self.since_erdp >= ERDP_UPDATE_INTERVAL {
            self.since_erdp = 0;
            self.write_erdp(false);
        }
    }

    /// One service pass ([`begin`](Self::begin) … [`finish`](Self::finish))
    /// that hands each event to `take` and stops at the first one it
    /// refuses (`take` returns `false`), leaving that event on the ring for
    /// the next pass. Nothing is lost when the consumer has no room.
    pub fn drain_while<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        mut take: impl FnMut(Event) -> bool,
    ) -> Drained {
        self.begin();
        let mut d = Drained {
            taken: 0,
            refused: false,
        };
        while let Some(ev) = self.peek_event(hal) {
            if !take(ev) {
                d.refused = true;
                break;
            }
            self.consume();
            d.taken += 1;
        }
        self.finish();
        d
    }

    /// End a service pass: publish the dequeue pointer and clear EHB
    /// (Linux `xhci_update_erst_dequeue(..., clear_ehb = true)`).
    #[inline]
    pub fn finish(&mut self) {
        self.since_erdp = 0;
        self.write_erdp(true);
    }

    /// One interrupt service pass as an iterator: [`begin`] now, one
    /// [`poll`] per item, [`finish`] when the iterator is dropped. What an
    /// interrupt handler calls:
    ///
    /// ```ignore
    /// for ev in intr.events(&hal) { route(ev) }
    /// ```
    ///
    /// [`begin`]: Interrupter::begin
    /// [`poll`]: Interrupter::poll
    /// [`finish`]: Interrupter::finish
    #[inline]
    pub fn events<'a, H: Barrier + ?Sized>(&'a mut self, hal: &'a H) -> Events<'a, M, D, H> {
        self.begin();
        Events { intr: self, hal }
    }

    /// Drain every pending event through `f` in one service pass.
    #[inline]
    pub fn drain<H: Barrier + ?Sized>(&mut self, hal: &H, mut f: impl FnMut(Event)) {
        for ev in self.events(hal) {
            f(ev);
        }
    }

    /// Write ERDP with the current dequeue pointer and segment index.
    /// Skipped if unchanged and EHB need not be cleared (spec 4.9.4: writes
    /// shall always advance the pointer).
    #[inline]
    fn write_erdp(&mut self, clear_ehb: bool) {
        if self.removed {
            return;
        }
        let deq = self.ring.dequeue_addr().0;
        if !clear_ehb {
            let cur = self.regs.read(InterrupterRegs::ERDP);
            if cur.0 == u64::MAX {
                self.mark_removed();
                return;
            }
            if (cur.0 & Erdp::PTR_MASK) == (deq & Erdp::PTR_MASK) {
                return;
            }
        }
        let v = Erdp(deq & Erdp::PTR_MASK)
            .with(Erdp::DESI, u64::from(self.ring.dequeue_segment() & 0x7))
            .with(Erdp::EHB, u64::from(clear_ehb));
        self.regs.write(InterrupterRegs::ERDP, v);
        // The final EHB write rearms the interrupt. A new event may
        // already have set EHB, so only all ones signals disappearance.
        if clear_ehb && self.regs.read(InterrupterRegs::ERDP).0 == u64::MAX {
            self.mark_removed();
        }
    }

    /// Reset the event ring consumer after a controller reset.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.removed = false;
        self.since_erdp = 0;
    }

    /// Raw read of the TRB at the dequeue slot (diagnostics).
    #[inline]
    #[must_use]
    pub fn peek_raw(&self) -> Option<Trb> {
        self.ring.peek()
    }
}

/// What [`Interrupter::drain_while`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Drained {
    /// Events taken and consumed.
    pub taken: u32,
    /// The pass stopped at an event the consumer refused; it is still on
    /// the ring.
    pub refused: bool,
}

/// One interrupt service pass over an [`Interrupter`]; see
/// [`Interrupter::events`]. Dropping it publishes the dequeue pointer and
/// clears EHB.
pub struct Events<'a, M: Mmio, D: DmaBuffer, H: ?Sized> {
    intr: &'a mut Interrupter<M, D>,
    hal: &'a H,
}

impl<M: Mmio, D: DmaBuffer, H: Barrier + ?Sized> Iterator for Events<'_, M, D, H> {
    type Item = Event;

    #[inline]
    fn next(&mut self) -> Option<Event> {
        self.intr.poll(self.hal)
    }
}

impl<M: Mmio, D: DmaBuffer, H: ?Sized> Drop for Events<'_, M, D, H> {
    #[inline]
    fn drop(&mut self) {
        self.intr.finish();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::NopHal;
    use hw::dma::HostDma;
    use std::vec;

    fn hal() -> NopHal {
        NopHal::new()
    }

    fn ring(segs: usize, per: u32) -> TransferRing<HostDma<std::vec::Vec<u8>>, 8> {
        let buf = HostDma::new(vec![0u8; segs * per as usize * 16], BusAddr(0x10000));
        TransferRing::new(buf, per, Quirks::SPURIOUS_SUCCESS, 0x110).unwrap()
    }

    fn event(
        ring: &TransferRing<HostDma<std::vec::Vec<u8>>, 8>,
        idx: u32,
        code: CompletionCode,
        residual: u32,
    ) -> TransferEvent {
        TransferEvent {
            trb_pointer: ring.ring().addr_of(idx).0,
            residual,
            code,
            event_data: false,
            ep_id: 2,
            slot_id: 1,
        }
    }

    #[test]
    fn data_stage_width_checked_before_writing_trbs() {
        let h = hal();
        for top in [u64::MAX, u64::from(u32::MAX)] {
            let mut r = ring(1, 16);
            if top == u64::from(u32::MAX) {
                r.quirks = Quirks::NO_64BIT_SUPPORT;
            }
            let next = r.dequeue_pointer();
            let mut bulk = BulkRequest {
                buffer: BusAddr(top - 16),
                len: 18,
                dir_in: true,
                max_packet: 512,
                token: 7,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            };
            let mut control = ControlRequest {
                setup: SetupPacket::get_descriptor(1, 0, 0, 18),
                buffer: bulk.buffer,
                token: 8,
                interrupter: 0,
            };
            let mut iso = IsochRequest {
                buffer: bulk.buffer,
                ..isoch(9, 18, None)
            };
            let outside = Err(Invalid::TransferRange {
                base: top - 16,
                len: 18,
            }
            .into());
            assert_eq!(r.queue_bulk(&h, &bulk), outside);
            assert_eq!(r.queue_control(&h, &control, false), outside);
            assert_eq!(r.queue_isoch(&h, &iso), outside);
            assert_eq!(r.dequeue_pointer(), next);
            assert_eq!(r.in_flight(), 0);
            bulk.buffer.0 -= 1;
            control.buffer = bulk.buffer;
            iso.buffer = bulk.buffer;
            r.queue_bulk(&h, &bulk).unwrap();
            r.queue_control(&h, &control, false).unwrap();
            r.queue_isoch(&h, &iso).unwrap();
            assert_eq!(r.in_flight(), 3);
        }
    }

    #[test]
    fn bulk_single_trb_completes() {
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x2000),
                len: 512,
                dir_in: true,
                max_packet: 512,
                token: 7,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        assert_eq!(r.in_flight(), 1);
        let t = r.ring().read_trb(0);
        let n = Normal::decode(&t);
        assert_eq!(n.length, 512);
        assert!(n.flags.ioc && n.flags.isp && !n.flags.chain);
        assert!(t.cycle());
        let c = r.complete(&event(&r, 0, CompletionCode::Success, 0));
        assert_eq!(
            c,
            Completion::Done(TdDone {
                token: 7,
                transferred: 512,
                code: CompletionCode::Success,
                recovery: Recovery::None
            })
        );
        assert_eq!(r.in_flight(), 0);
        assert_eq!(r.ring().index().dequeue(), 1);
    }

    #[test]
    fn bulk_splits_at_64k_and_links_with_alignment() {
        // 4-TRB segments: 3 payload TRBs then a link. Buffer 0x1fe00 .. +0x30000
        // crosses 64K boundaries at 0x20000 and 0x30000.
        let mut r = ring(4, 4);
        let hal = hal();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x1fe00),
                len: 0x30000,
                dir_in: false,
                max_packet: 1024,
                token: 1,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        // First TRB is 0x200 (to boundary) < maxp and would not sit before a
        // link (enqueue 0, link at 3), so no pad. Let us read the TRBs back.
        let mut i = 0;
        let mut sum = 0;
        let mut lens = vec![];
        loop {
            let t = r.ring().read_trb(i);
            if t.is_link() {
                i = r.ring().index().next(i - 1);
                continue;
            }
            let n = Normal::decode(&t);
            lens.push(n.length);
            sum += n.length;
            if !n.flags.chain {
                break;
            }
            i = r.ring().index().next(i);
        }
        assert_eq!(sum, 0x30000);
        // TRB before the first link (index 2) must leave the running total
        // packet aligned: 0x200 + 0x10000 + x with x = 0x10000 - 0x200 = 0xfe00.
        assert_eq!(lens[0], 0x200);
        assert_eq!(lens[1], 0x10000);
        assert_eq!((lens[0] + lens[1] + lens[2]) % 1024, 0);
        // No TRB crosses a 64K boundary.
        let mut addr = 0x1fe00u64;
        for l in &lens {
            assert_eq!(addr >> 16, (addr + u64::from(*l) - 1) >> 16);
            addr += u64::from(*l);
        }
    }

    #[test]
    fn short_first_trb_before_link_is_padded() {
        let mut r = ring(4, 4);
        let hal = hal();
        // Move enqueue to index 2 (right before link at 3).
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x9000),
                len: 0,
                dir_in: false,
                max_packet: 512,
                token: 1,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x9000),
                len: 0,
                dir_in: false,
                max_packet: 512,
                token: 2,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        assert_eq!(r.ring().index().enqueue(), 2);
        // First chunk 0x100 bytes (< maxp) with more to come: pad a No Op.
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0xff00),
                len: 0x1000,
                dir_in: false,
                max_packet: 512,
                token: 3,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        assert!(r.ring().read_trb(2).is_noop());
        assert_eq!(Normal::decode(&r.ring().read_trb(4)).length, 0x100);
    }

    #[test]
    fn short_packet_then_spurious_success() {
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x40000),
                len: 0x20000,
                dir_in: true,
                max_packet: 512,
                token: 3,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        // Two 64K TRBs at 0 and 1 (the buffer is 64K aligned). Short on the first: 100 bytes left.
        let c = r.complete(&event(&r, 0, CompletionCode::ShortPacket, 100));
        assert_eq!(
            c,
            Completion::Done(TdDone {
                token: 3,
                transferred: 0x10000 - 100,
                code: CompletionCode::ShortPacket,
                recovery: Recovery::None
            })
        );
        // Spurious success for the IOC TRB.
        assert_eq!(
            r.complete(&event(&r, 1, CompletionCode::Success, 0)),
            Completion::Ignored
        );
        assert_eq!(r.in_flight(), 0);
    }

    #[test]
    fn stall_reports_reset_and_dequeue() {
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x2000),
                len: 512,
                dir_in: true,
                max_packet: 512,
                token: 1,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x3000),
                len: 512,
                dir_in: true,
                max_packet: 512,
                token: 2,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        let c = r.complete(&event(&r, 0, CompletionCode::StallError, 512));
        let next = r.ring().addr_of(1);
        assert_eq!(
            c,
            Completion::Done(TdDone {
                token: 1,
                transferred: 0,
                code: CompletionCode::StallError,
                recovery: Recovery::ResetEndpoint {
                    dequeue: next,
                    dcs: true
                }
            })
        );
        assert_eq!(r.ring().index().dequeue(), 1);
        assert_eq!(r.in_flight(), 1);
    }

    #[test]
    fn control_stages() {
        let mut r = ring(1, 16);
        let hal = hal();
        let setup = SetupPacket::get_descriptor(1, 0, 0, 18);
        r.queue_control(
            &hal,
            &ControlRequest {
                setup,
                buffer: BusAddr(0x5000),
                token: 9,
                interrupter: 0,
            },
            false,
        )
        .unwrap();
        let s = SetupStage::decode(&r.ring().read_trb(0)).unwrap();
        assert_eq!(s.trt, TransferType::In);
        assert_eq!(s.setup, setup);
        let d = DataStage::decode(&r.ring().read_trb(1));
        assert!(d.dir_in && d.flags.isp && !d.flags.chain);
        assert_eq!(d.length, 18);
        let st = StatusStage::decode(&r.ring().read_trb(2));
        assert!(!st.dir_in && st.ioc);
        // Short data stage (device sent 8), then status.
        assert_eq!(
            r.complete(&event(&r, 1, CompletionCode::ShortPacket, 10)),
            Completion::Partial
        );
        let c = r.complete(&event(&r, 2, CompletionCode::Success, 0));
        assert_eq!(
            c,
            Completion::Done(TdDone {
                token: 9,
                transferred: 8,
                code: CompletionCode::ShortPacket,
                recovery: Recovery::None
            })
        );
        // No-data OUT control: status is IN.
        r.queue_control(
            &hal,
            &ControlRequest {
                setup: SetupPacket::set_configuration(1),
                buffer: BusAddr(0),
                token: 10,
                interrupter: 0,
            },
            false,
        )
        .unwrap();
        assert!(StatusStage::decode(&r.ring().read_trb(4)).dir_in);
        assert_eq!(
            SetupStage::decode(&r.ring().read_trb(3)).unwrap().trt,
            TransferType::NoData
        );
        let c = r.complete(&event(&r, 4, CompletionCode::Success, 0));
        assert_eq!(
            c,
            Completion::Done(TdDone {
                token: 10,
                transferred: 0,
                code: CompletionCode::Success,
                recovery: Recovery::None
            })
        );
    }

    #[test]
    fn stop_and_cancel() {
        let mut r = ring(1, 16);
        let hal = hal();
        for t in 1..=3 {
            r.queue_bulk(
                &hal,
                &BulkRequest {
                    buffer: BusAddr(0x2000),
                    len: 1024,
                    dir_in: false,
                    max_packet: 512,
                    token: t,
                    event_data: None,
                    zero_packet: false,
                    interrupter: 0,
                },
            )
            .unwrap();
        }
        // Stopped on TD 1 after 512 bytes.
        let c = r.complete(&event(&r, 0, CompletionCode::Stopped, 512));
        assert_eq!(
            c,
            Completion::Stopped {
                token: 1,
                transferred: 512
            }
        );
        assert_eq!(r.in_flight(), 3);
        // Cancel TD 2 (controller not on it): No Ops, nothing to program.
        assert_eq!(
            r.cancel(&hal, 2, r.ring().addr_of(0)),
            Some(CancelAction::NoOped)
        );
        assert!(r.ring().read_trb(1).is_noop());
        // Cancel TD 1 (controller on it): move dequeue to TD 3.
        assert_eq!(
            r.cancel(&hal, 1, r.ring().addr_of(0)),
            Some(CancelAction::SetDequeue {
                dequeue: r.ring().addr_of(2),
                dcs: true
            })
        );
        assert_eq!(r.in_flight(), 1);
        assert_eq!(r.oldest(), Some(3));
        assert_eq!(r.cancel(&hal, 42, BusAddr(0)), None);
        // Force Stopped Event pointing at a no-op'd TRB is ignored.
        assert_eq!(
            r.complete(&event(&r, 1, CompletionCode::StoppedLengthInvalid, 0)),
            Completion::Ignored
        );
    }

    #[test]
    fn soft_retry_budget() {
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x2000),
                len: 512,
                dir_in: false,
                max_packet: 512,
                token: 1,
                event_data: None,
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        for _ in 0..crate::ctrl::Retries::LINUX.soft_retry {
            assert_eq!(
                r.complete(&event(&r, 0, CompletionCode::UsbTransactionError, 512)),
                Completion::SoftRetry { token: 1 }
            );
        }
        match r.complete(&event(&r, 0, CompletionCode::UsbTransactionError, 512)) {
            Completion::Done(d) => {
                assert_eq!(d.code, CompletionCode::UsbTransactionError);
                assert!(matches!(d.recovery, Recovery::ResetEndpoint { .. }));
            }
            c => panic!("{c:?}"),
        }
    }

    #[test]
    fn event_data_td() {
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_bulk(
            &hal,
            &BulkRequest {
                buffer: BusAddr(0x2000),
                len: 2048,
                dir_in: true,
                max_packet: 512,
                token: 5,
                event_data: Some(0xdead_beef),
                zero_packet: false,
                interrupter: 0,
            },
        )
        .unwrap();
        let n = Normal::decode(&r.ring().read_trb(0));
        assert!(n.flags.chain && !n.flags.ioc && !n.flags.isp);
        let ed = EventData::decode(&r.ring().read_trb(1));
        assert_eq!(ed.data, 0xdead_beef);
        assert!(ed.ioc);
        let ev = TransferEvent {
            trb_pointer: 0xdead_beef,
            residual: 1500,
            code: CompletionCode::ShortPacket,
            event_data: true,
            ep_id: 3,
            slot_id: 1,
        };
        assert_eq!(
            r.complete(&ev),
            Completion::Done(TdDone {
                token: 5,
                transferred: 1500,
                code: CompletionCode::ShortPacket,
                recovery: Recovery::None
            })
        );
    }

    fn isoch(token: u32, len: u32, frame: Option<u16>) -> IsochRequest {
        IsochRequest {
            buffer: BusAddr(0x3000),
            len,
            dir_in: true,
            max_packet: 1024,
            max_burst: 3,
            superspeed: true,
            frame,
            token,
            interrupter: 0,
        }
    }

    #[test]
    fn isoch_td_layout() {
        // 10 packets of 1024 in bursts of 4 (xhci_queue_isoc_tx).
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_isoch(&hal, &isoch(1, 10 * 1024, None)).unwrap();
        let t = r.ring().read_trb(0);
        assert_eq!(t.trb_type(), Some(TrbType::Isoch));
        let i = Isoch::decode(&t);
        assert_eq!((i.tbc, i.tlbpc, i.sia, i.length), (2, 1, true, 10 * 1024));
        assert!(i.flags.ioc && i.flags.isp && !i.flags.chain);
        assert!(t.cycle());
        // A Frame ID instead of SIA; a buffer over 64 KiB chains a Normal.
        let mut r = ring(1, 16);
        let req = IsochRequest {
            buffer: BusAddr(0xff00),
            len: 0x200,
            ..isoch(2, 0, Some(0x7ab))
        };
        r.queue_isoch(&hal, &req).unwrap();
        let i = Isoch::decode(&r.ring().read_trb(0));
        assert_eq!((i.sia, i.frame_id, i.length), (false, 0x7ab, 0x100));
        assert!(i.flags.chain && !i.flags.ioc);
        let n = Normal::decode(&r.ring().read_trb(1));
        assert_eq!((n.buffer, n.length), (0x10000, 0x100));
        assert!(n.flags.ioc && !n.flags.chain);
    }

    fn split(token: u32) -> IsochRequest {
        IsochRequest {
            buffer: BusAddr(0xff00),
            ..isoch(token, 0x200, None)
        }
    }

    #[test]
    fn isoch_dma_ownership_survives_every_mid_td_error() {
        let h = hal();
        for code in [
            CompletionCode::UsbTransactionError,
            CompletionCode::BabbleDetectedError,
            CompletionCode::MissedServiceError,
            CompletionCode::IsochBufferOverrun,
        ] {
            let mut r = ring(1, 16);
            r.queue_isoch_batch(&h, &[split(31), isoch(32, 8, None)])
                .unwrap();
            let deq = r.dequeue_pointer();
            let initial = event(&r, 0, code, 23);
            assert_eq!(r.complete(&initial), Completion::Partial);
            let later = event(&r, 2, CompletionCode::Success, 0);
            assert_eq!(
                r.complete(&TransferEvent {
                    event_data: true,
                    ..later
                }),
                Completion::Ignored
            );
            let xrun = event(&r, 2, CompletionCode::RingOverrun, 0);
            assert_eq!(r.complete(&xrun), Completion::Ignored);
            let stop = event(&r, 1, CompletionCode::StoppedLengthInvalid, 0);
            assert_eq!(
                r.complete(&stop),
                Completion::Stopped {
                    token: 31,
                    transferred: 233
                }
            );
            assert_eq!(
                r.complete(&event(&r, 0, CompletionCode::ShortPacket, 9)),
                Completion::Partial
            );
            assert_eq!((r.in_flight(), r.dequeue_pointer()), (2, deq));
            let final_event = event(&r, 1, CompletionCode::Success, 0);
            assert_eq!(
                r.complete(&final_event),
                Completion::Done(TdDone {
                    token: 31,
                    transferred: 233,
                    code,
                    recovery: Recovery::None,
                })
            );
            assert!(matches!(r.complete(&later),Completion::Done(d) if d.token == 32));
            assert_eq!(r.in_flight(), 0);
        }
    }

    #[test]
    fn a_later_isoch_event_preserves_the_first_error_and_progress() {
        let mut r = ring(1, 16);
        r.queue_isoch_batch(&hal(), &[split(1), isoch(2, 8, None)])
            .unwrap();
        let code = CompletionCode::UsbTransactionError;
        assert_eq!(r.complete(&event(&r, 0, code, 1)), Completion::Partial);
        let later = event(&r, 2, CompletionCode::ShortPacket, 6);
        assert_eq!(
            r.complete(&later),
            Completion::Skipped(TdDone {
                token: 1,
                transferred: 255,
                code,
                recovery: Recovery::None,
            })
        );
        assert!(
            matches!(r.complete(&later),Completion::Done(d) if d.token == 2 && d.transferred==2)
        );
    }

    #[test]
    fn preflight_an_entire_isoch_batch_before_publication() {
        let h = hal();
        let mut r = ring(1, 8);
        let good = isoch(1, 77, None);
        let next = *r.ring().index();
        let bad = Err(Invalid::Isoch.into());
        assert_eq!(r.queue_isoch_batch(&h, &[]), bad);
        for last in [
            IsochRequest {
                dir_in: false,
                ..good
            },
            IsochRequest {
                interrupter: 1,
                ..good
            },
            IsochRequest {
                len: 16 * 1024 + 1,
                ..good
            },
            IsochRequest {
                max_packet: 0,
                ..good
            },
            IsochRequest {
                interrupter: 1024,
                ..good
            },
            IsochRequest {
                max_burst: 16,
                ..good
            },
        ] {
            assert_eq!(r.queue_isoch_batch(&h, &[good, last]), bad);
        }
        let invalid = IsochRequest {
            buffer: BusAddr(u64::MAX),
            ..good
        };
        assert!(matches!(
            r.queue_isoch_batch(&h, &[good, invalid]),
            Err(Error::Invalid(Invalid::TransferRange { .. }))
        ));
        let full = Err(Invalid::RingFull.into());
        assert_eq!(r.queue_isoch_batch(&h, &[split(1); 4]), full);
        assert_eq!(r.queue_isoch_batch(&h, &[good; 9]), full);
        assert_eq!(*r.ring().index(), next);
        assert_eq!(r.in_flight(), 0);
        assert!(!r.ring().read_trb(0).cycle());
        r.queue_isoch_batch(&h, &[split(7), good]).unwrap();
        assert!(!Isoch::decode(&r.ring().read_trb(0)).flags.bei);
        assert!(Normal::decode(&r.ring().read_trb(1)).flags.bei);
        assert!(!Isoch::decode(&r.ring().read_trb(2)).flags.bei);
    }

    #[test]
    fn isoch_batch_crosses_links_and_wrap_with_periodic_interrupts() {
        let h = hal();
        let mut r = ring(2, 4);
        let batch = [isoch(4, 0, None); 4];
        for (version, budget) in [(0x96, 4), (0x100, 2), (0x110, 4)] {
            r.hci_version = version;
            let mut idx = *r.ring().index();
            r.queue_isoch_iter(&h, batch.iter().copied(), budget)
                .unwrap();
            for i in 1..=4 {
                let at = idx.enqueue();
                let trb = r.ring().read_trb(at);
                let f = Isoch::decode(&trb).flags;
                assert_eq!(trb.cycle(), idx.cycle());
                assert_eq!(f.bei, version >= 0x100 && i % budget != 0 && i != 4);
                assert!(f.ioc);
                let done = event(&r, at, CompletionCode::Success, 0);
                assert!(matches!(r.complete(&done), Completion::Done(_)));
                idx.push().unwrap();
            }
            assert_eq!(r.in_flight(), 0);
        }
    }

    #[test]
    fn an_isoch_xrun_naming_a_queued_td_completes_nothing() {
        // The ring ran empty, then TD 1 was queued at the enqueue pointer:
        // the Ring Underrun event names it but must not complete it.
        let mut r = ring(1, 16);
        let hal = hal();
        r.queue_isoch(&hal, &isoch(1, 192, None)).unwrap();
        for code in [CompletionCode::RingUnderrun, CompletionCode::RingOverrun] {
            assert_eq!(r.complete(&event(&r, 0, code, 0)), Completion::Ignored);
        }
        let Completion::Done(d) = r.complete(&event(&r, 0, CompletionCode::Success, 0)) else {
            panic!()
        };
        assert_eq!(
            (d.token, d.transferred, d.code),
            (1, 192, CompletionCode::Success)
        );
    }

    #[test]
    fn isoch_errors_do_not_halt_and_skips_are_reported() {
        let mut r = ring(1, 16);
        let hal = hal();
        for t in 1..=3 {
            r.queue_isoch(&hal, &isoch(t, 1024, None)).unwrap();
        }
        // A transaction error on TD 1: done, endpoint keeps running.
        let c = r.complete(&event(&r, 0, CompletionCode::UsbTransactionError, 1024));
        let Completion::Done(d) = c else {
            panic!("{c:?}")
        };
        assert_eq!((d.token, d.recovery), (1, Recovery::None));
        // A pointer-less Missed Service event is ignored...
        let mut ev = event(&r, 1, CompletionCode::MissedServiceError, 0);
        ev.trb_pointer = 0;
        assert_eq!(r.complete(&ev), Completion::Ignored);
        // ...and the next event, for TD 3, skips TD 2 first.
        let ev = event(&r, 2, CompletionCode::ShortPacket, 24);
        assert_eq!(
            r.complete(&ev),
            Completion::Skipped(TdDone {
                token: 2,
                transferred: 0,
                code: CompletionCode::MissedServiceError,
                recovery: Recovery::None,
            })
        );
        let Completion::Done(d) = r.complete(&ev) else {
            panic!()
        };
        assert_eq!(
            (d.token, d.transferred, d.code),
            (3, 1000, CompletionCode::ShortPacket)
        );
        assert_eq!(r.in_flight(), 0);
        // Late events on an isoch ring are ignored, not unmatched.
        assert_eq!(r.complete(&ev), Completion::Ignored);
        // A reset ring is a plain ring again.
        r.reset();
        assert_eq!(r.complete(&ev), Completion::Unmatched);
    }

    #[test]
    fn ring_full_and_fifo_full() {
        let mut r = ring(1, 16);
        let hal = hal();
        // 15 payload slots, one kept free; each TD needs trbs + trbs/15 + 2.
        let mut n = 0;
        while r
            .queue_bulk(
                &hal,
                &BulkRequest {
                    buffer: BusAddr(0x2000),
                    len: 8,
                    dir_in: false,
                    max_packet: 8,
                    token: n,
                    event_data: None,
                    zero_packet: false,
                    interrupter: 0,
                },
            )
            .is_ok()
        {
            n += 1;
        }
        assert!(n >= 8 - 1 || r.in_flight() == 8);
        assert_eq!(r.abandon_all(), n as usize);
        assert_eq!(r.in_flight(), 0);
    }
}
