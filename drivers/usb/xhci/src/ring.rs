//! TRB rings over caller-owned memory (spec 4.9; Linux `struct xhci_ring`,
//! `inc_enq`, `inc_deq`, `xhci_initialize_ring_segments`).
//!
//! A command or transfer ring is one [`DmaBuffer`] carved into equal
//! segments of `trbs_per_segment` TRBs. The last TRB of every segment is a
//! Link TRB to the next segment; the last segment's link points back to the
//! first and carries Toggle Cycle. The producer index arithmetic lives in
//! [`RingIndex`], a pure value with a property-tested model, so the DMA
//! layer in [`TrbRing`] is a thin shell.
//!
//! Cycle bit rules (spec 4.9.2): the producer writes TRBs with its Producer
//! Cycle State; the controller owns a TRB whose cycle bit equals its
//! Consumer Cycle State. Passing a Toggle Cycle link flips both.
//!
//! Deviations from Linux, chosen because they are the pure rule:
//!
//! * Linux leaves `enqueue` parked on a Link TRB at the end of a TD and
//!   processes the link at the next `prepare_ring()`. Here a link is always
//!   stepped over as soon as the enqueue index reaches it, so the enqueue
//!   index never rests on a link. Spec 4.9.2.2 allows either; stepping
//!   eagerly means Set TR Dequeue Pointer never targets a link TRB, which
//!   Linux has to special-case ("Avoid moving dequeue to a link trb (empty
//!   ring) as it causes issues on some hosts").
//! * Linux knows ring occupancy from its TD list; here the ring keeps one
//!   TRB free (Linux `Ring` convention) and tracks occupancy from the
//!   dequeue index the caller advances as TDs complete.

use hw::dma::{BusAddr, DmaBuffer};
use hw::hal::{Barrier, Fence};

use crate::error::{Error, Invalid, Result};
use crate::wire::{Link, Trb, TrbType};

/// Linux's segment size (`TRBS_PER_SEGMENT`); any multiple of 4 above 16
/// works, this one keeps a segment to a page.
pub const TRBS_PER_SEGMENT: u32 = 256;
/// Bytes of a 256-TRB segment (`TRB_SEGMENT_SIZE`).
pub const TRB_SEGMENT_SIZE: usize = TRBS_PER_SEGMENT as usize * Trb::SIZE;

/// Producer-side index arithmetic for a segmented ring with Link TRBs.
///
/// Indices are global TRB numbers `0..segments * trbs_per_segment`; the
/// index `s * trbs_per_segment + trbs_per_segment - 1` is segment `s`'s Link
/// TRB. `enqueue` and `dequeue` never point at a link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingIndex {
    segments: u32,
    per_segment: u32,
    enqueue: u32,
    dequeue: u32,
    cycle: bool,
}

impl RingIndex {
    /// A ring of `segments` segments of `per_segment` TRBs (at least 2 each,
    /// one of which is the link).
    #[must_use]
    pub const fn new(segments: u32, per_segment: u32) -> Self {
        assert!(segments >= 1, "ring needs a segment");
        assert!(per_segment >= 2, "segment needs a TRB besides its link");
        Self {
            segments,
            per_segment,
            enqueue: 0,
            dequeue: 0,
            cycle: true,
        }
    }

    /// Segments.
    #[inline(always)]
    #[must_use]
    pub const fn segments(&self) -> u32 {
        self.segments
    }
    /// TRBs per segment, including the link.
    #[inline(always)]
    #[must_use]
    pub const fn per_segment(&self) -> u32 {
        self.per_segment
    }
    /// Total TRB slots including links.
    #[inline(always)]
    #[must_use]
    pub const fn total(&self) -> u32 {
        self.segments * self.per_segment
    }
    /// Non-link slots.
    #[inline(always)]
    #[must_use]
    pub const fn capacity(&self) -> u32 {
        self.segments * (self.per_segment - 1)
    }
    /// Producer Cycle State.
    #[inline(always)]
    #[must_use]
    pub const fn cycle(&self) -> bool {
        self.cycle
    }
    /// Enqueue index (never a link).
    #[inline(always)]
    #[must_use]
    pub const fn enqueue(&self) -> u32 {
        self.enqueue
    }
    /// Dequeue index (never a link).
    #[inline(always)]
    #[must_use]
    pub const fn dequeue(&self) -> u32 {
        self.dequeue
    }
    /// Is index `i` a Link TRB slot?
    #[inline(always)]
    #[must_use]
    pub const fn is_link(&self, i: u32) -> bool {
        i % self.per_segment == self.per_segment - 1
    }
    /// Is `i` the last segment's link (the one with Toggle Cycle)?
    #[inline(always)]
    #[must_use]
    pub const fn is_toggle_link(&self, i: u32) -> bool {
        i == self.total() - 1
    }
    /// Segment number of index `i`.
    #[inline(always)]
    #[must_use]
    pub const fn segment_of(&self, i: u32) -> u32 {
        i / self.per_segment
    }
    /// The index after `i`, skipping the link slot (and wrapping).
    #[inline(always)]
    #[must_use]
    pub const fn next(&self, i: u32) -> u32 {
        let n = if i + 1 == self.total() { 0 } else { i + 1 };
        if self.is_link(n) {
            if n + 1 == self.total() { 0 } else { n + 1 }
        } else {
            n
        }
    }
    /// Number of non-link slots from `from` (inclusive) to `to`
    /// (exclusive), walking forward with wrap.
    #[inline]
    #[must_use]
    pub const fn distance(&self, from: u32, to: u32) -> u32 {
        let total = self.total();
        let span = if to >= from {
            to - from
        } else {
            total - from + to
        };
        // Links in [from, from + span): one per segment boundary crossed.
        let links = (from % self.per_segment + span) / self.per_segment;
        span - links
    }
    /// Non-link TRBs between dequeue and enqueue.
    #[inline(always)]
    #[must_use]
    pub const fn used(&self) -> u32 {
        self.distance(self.dequeue, self.enqueue)
    }
    /// TRBs that can still be pushed (one slot is kept free so that a full
    /// ring is distinguishable from an empty one).
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.capacity() - 1 - self.used()
    }
    /// Is the ring empty?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.enqueue == self.dequeue
    }

    /// Claim the enqueue slot and advance. Returns `(index, link)` where
    /// `link` is `Some(link index)` if a Link TRB was stepped over on the
    /// way to the new enqueue index; the caller must then hand that link to
    /// the controller. The cycle state flips if the link had Toggle Cycle.
    #[inline]
    pub fn push(&mut self) -> Option<(u32, Option<u32>)> {
        if self.free() == 0 {
            return None;
        }
        let slot = self.enqueue;
        let mut n = slot + 1;
        let mut link = None;
        if self.is_link(n) {
            link = Some(n);
            if self.is_toggle_link(n) {
                self.cycle = !self.cycle;
                n = 0;
            } else {
                n += 1;
            }
        }
        self.enqueue = n;
        Some((slot, link))
    }

    /// Set the dequeue index to the slot after `completed` (the controller
    /// has consumed everything up to and including it). Returns `false` and
    /// leaves the ring alone if `completed` is out of range or a link.
    #[inline]
    #[must_use]
    pub fn retire_through(&mut self, completed: u32) -> bool {
        if completed >= self.total() || self.is_link(completed) {
            return false;
        }
        self.dequeue = self.next(completed);
        true
    }

    /// Set the dequeue index directly (after a Set TR Dequeue Pointer).
    #[inline]
    #[must_use]
    pub fn set_dequeue(&mut self, i: u32) -> bool {
        if i >= self.total() || self.is_link(i) {
            return false;
        }
        self.dequeue = i;
        true
    }

    /// Back to the initial state.
    #[inline]
    pub fn reset(&mut self) {
        self.enqueue = 0;
        self.dequeue = 0;
        self.cycle = true;
    }
}

/// A command or transfer ring: [`RingIndex`] over a [`DmaBuffer`].
///
/// The buffer's length determines the segment count. Link TRBs are written
/// by [`TrbRing::new`]; the whole buffer is zeroed first because "all
/// components of all Command and Transfer TRBs shall be initialized to 0"
/// (Linux `xhci_segment_alloc` comment, spec 4.9.2).
#[derive(Debug)]
pub struct TrbRing<D> {
    buf: D,
    index: RingIndex,
    /// Set the chain bit on every link TRB regardless of the TD (Linux
    /// `xhci_link_chain_quirk`: 0.95 hosts, and AMD 0.96 / NEC isoch rings).
    chain_links: bool,
}

impl<D: DmaBuffer> TrbRing<D> {
    /// Give the memory back (once the controller no longer fetches from it).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// Build a ring over `buf` with segments of `trbs_per_segment` TRBs.
    ///
    /// `buf` must be 64-byte aligned (the command ring requires it, spec
    /// 6.1) and a whole number of segments long. Returns
    /// `Error::Invalid` otherwise.
    pub fn new(mut buf: D, trbs_per_segment: u32, chain_links: bool) -> Result<Self> {
        let seg_bytes = trbs_per_segment as usize * Trb::SIZE;
        if trbs_per_segment < 2 || !buf.len().is_multiple_of(seg_bytes) {
            return Err(Invalid::RingGeometry { trbs_per_segment }.into());
        }
        crate::mem::check_buffer(&buf, seg_bytes)?;
        let segments = (buf.len() / seg_bytes) as u32;
        buf.zero(0, buf.len());
        // The controller reads every byte (the cycle bits above all): the
        // zeroes must reach memory before the ring is handed over.
        buf.sync_for_device(0, buf.len());
        let mut ring = Self {
            buf,
            index: RingIndex::new(segments, trbs_per_segment),
            chain_links,
        };
        ring.write_links();
        Ok(ring)
    }

    /// Write the Link TRB at the end of every segment (Linux
    /// `xhci_set_link_trb` + `LINK_TOGGLE` on the last; spec 4.9.2.1 and
    /// 6.4.4.1). Links start with cycle 0: not yet owned by the controller.
    fn write_links(&mut self) {
        let per = self.index.per_segment();
        for s in 0..self.index.segments() {
            let link_idx = s * per + per - 1;
            let next_seg = if s + 1 == self.index.segments() {
                0
            } else {
                s + 1
            };
            let link = Link {
                segment: self.addr_of(next_seg * per).0,
                interrupter: 0,
                toggle_cycle: self.index.is_toggle_link(link_idx),
                chain: self.chain_links,
                ioc: false,
            };
            self.write_trb_initial(link_idx, link.encode(false));
        }
    }

    /// The pure index state.
    #[inline(always)]
    #[must_use]
    pub fn index(&self) -> &RingIndex {
        &self.index
    }
    /// The backing buffer.
    #[inline(always)]
    #[must_use]
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// The backing buffer, writable: for reusing an idle ring's memory;
    /// [`reset`](Self::reset) before using it as a ring again.
    #[inline(always)]
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// Bus address of TRB slot `i`.
    #[inline(always)]
    #[must_use]
    pub fn addr_of(&self, i: u32) -> BusAddr {
        self.buf.bus_addr_at(i as usize * Trb::SIZE)
    }
    /// Slot index of a TRB bus address inside this ring, if it is one.
    #[inline(always)]
    #[must_use]
    pub fn index_of(&self, addr: BusAddr) -> Option<u32> {
        let base = self.buf.bus_addr().0;
        let off = addr.0.checked_sub(base)?;
        if off % Trb::SIZE as u64 != 0 || off >= self.buf.len() as u64 {
            return None;
        }
        Some((off / Trb::SIZE as u64) as u32)
    }
    /// Bus address of the enqueue slot: where the next TRB goes.
    #[inline(always)]
    #[must_use]
    pub fn enqueue_addr(&self) -> BusAddr {
        self.addr_of(self.index.enqueue())
    }
    /// Bus address of the dequeue slot.
    #[inline(always)]
    #[must_use]
    pub fn dequeue_addr(&self) -> BusAddr {
        self.addr_of(self.index.dequeue())
    }
    /// Producer Cycle State.
    #[inline(always)]
    #[must_use]
    pub fn cycle(&self) -> bool {
        self.index.cycle()
    }
    /// Free TRB slots.
    #[inline(always)]
    #[must_use]
    pub fn free(&self) -> u32 {
        self.index.free()
    }

    /// Read TRB `i` back from memory.
    ///
    /// The ring is the controller's once handed over (the DMA API's
    /// ownership rule), so the read is bracketed by `sync_for_cpu`.
    #[inline]
    #[must_use]
    pub fn read_trb(&self, i: u32) -> Trb {
        let off = i as usize * Trb::SIZE;
        self.buf.sync_for_cpu(off, Trb::SIZE);
        Trb::new(
            self.buf.read_u32_le(off),
            self.buf.read_u32_le(off + 4),
            self.buf.read_u32_le(off + 8),
            self.buf.read_u32_le(off + 12),
        )
    }

    /// Write TRB `i` on a ring the controller does not own yet (the initial
    /// links, a reset): plain stores, published with `sync_for_device`.
    #[inline(always)]
    fn write_trb_initial(&mut self, i: u32, trb: Trb) {
        let off = i as usize * Trb::SIZE;
        self.buf.write_u32_le(off, trb.dw[0]);
        self.buf.write_u32_le(off + 4, trb.dw[1]);
        self.buf.write_u32_le(off + 8, trb.dw[2]);
        self.buf.write_u32_le(off + 12, trb.dw[3]);
        self.buf.sync_for_device(off, Trb::SIZE);
    }

    /// Write TRB `i` on a live ring: parameter and status, then
    /// [`Fence::DmaWrite`], then the control dword, so a controller racing
    /// us never sees a valid cycle bit on a half-written TRB (Linux
    /// `queue_trb`: `wmb()` before `field[3]`).
    #[inline(always)]
    fn write_trb<H: Barrier + ?Sized>(&mut self, hal: &H, i: u32, trb: Trb) {
        let off = i as usize * Trb::SIZE;
        self.buf.write_u32_le(off, trb.dw[0]);
        self.buf.write_u32_le(off + 4, trb.dw[1]);
        self.buf.write_u32_le(off + 8, trb.dw[2]);
        self.buf.sync_for_device(off, 12);
        hal.fence(Fence::DmaWrite);
        self.buf.write_u32_le(off + 12, trb.dw[3]);
        self.buf.sync_for_device(off + 12, 4);
    }

    /// Enqueue `trb` with cycle bit `cycle`, stepping over a Link TRB if the
    /// next slot is one. The link's chain bit is set to `trb`'s (the "chain
    /// across link" rule, spec 4.11.5.1: a TD may span a link only if the
    /// link is chained) unless the ring forces chained links, and its cycle
    /// bit is set to the producer's so the controller follows it (Linux
    /// `inc_enq_past_link`: chain, `wmb()`, cycle).
    ///
    /// Returns the slot index, or `Error::Invalid(Invalid::RingFull)`.
    #[inline]
    pub fn push_raw<H: Barrier + ?Sized>(&mut self, hal: &H, trb: Trb, cycle: bool) -> Result<u32> {
        let cycle_before = self.index.cycle();
        let (slot, link) = self.index.push().ok_or(Error::Invalid(Invalid::RingFull))?;
        self.write_trb(hal, slot, trb.with_cycle(cycle));
        if let Some(l) = link {
            let link_trb = self.read_trb(l);
            let chain = self.chain_links || trb.chain();
            self.write_trb(hal, l, link_trb.with_chain(chain).with_cycle(cycle_before));
        }
        Ok(slot)
    }

    /// Enqueue `trb` owned by the controller immediately (cycle bit =
    /// producer cycle state). For single-TRB TDs and commands.
    #[inline(always)]
    pub fn push<H: Barrier + ?Sized>(&mut self, hal: &H, trb: Trb) -> Result<u32> {
        let c = self.index.cycle();
        self.push_raw(hal, trb, c)
    }

    /// Start a multi-TRB TD: the first TRB is pushed with the *inverted*
    /// cycle bit so the controller cannot start on a partial TD, and
    /// [`TrbRing::commit`] flips it once every TRB is in place (Linux
    /// `giveback_first_trb`). Returns the handle `commit` needs, or
    /// `Error::Invalid(Invalid::RingFull)` if fewer than `trbs` slots are free.
    #[inline]
    pub fn begin_td(&mut self, trbs: u32) -> Result<TdStart> {
        if self.index.free() < trbs {
            return Err(Error::Invalid(Invalid::RingFull));
        }
        Ok(TdStart {
            first: self.index.enqueue(),
            cycle: self.index.cycle(),
            pending: true,
            control: 0,
        })
    }

    /// Push one TRB of a TD begun with [`TrbRing::begin_td`].
    #[inline]
    pub fn push_td_trb<H: Barrier + ?Sized>(
        &mut self,
        hal: &H,
        td: &mut TdStart,
        trb: Trb,
    ) -> Result<u32> {
        if td.pending {
            td.pending = false;
            td.control = trb.control();
            self.push_raw(hal, trb, !td.cycle)
        } else {
            let c = self.index.cycle();
            self.push_raw(hal, trb, c)
        }
    }

    /// Hand the TD to the controller: [`Fence::DmaWrite`] so every TRB of
    /// the TD is visible, then the first TRB's real cycle bit (Linux
    /// `giveback_first_trb`: "Make sure TRB is fully written before giving
    /// it to the controller", `wmb()`).
    #[inline(always)]
    pub fn commit<H: Barrier + ?Sized>(&mut self, hal: &H, td: &TdStart) {
        let off = td.first as usize * Trb::SIZE + 12;
        hal.fence(Fence::DmaWrite);
        self.buf
            .write_u32_le(off, (td.control & !1) | u32::from(td.cycle));
        self.buf.sync_for_device(off, 4);
    }

    /// Record that the controller has consumed every TRB through slot `i`.
    #[inline(always)]
    pub fn retire_through(&mut self, i: u32) -> bool {
        self.index.retire_through(i)
    }

    /// Record a new dequeue index (after Set TR Dequeue Pointer).
    #[inline(always)]
    pub fn set_dequeue(&mut self, i: u32) -> bool {
        self.index.set_dequeue(i)
    }

    /// Turn slot `i` into a No Op TRB of `noop_type`, keeping its cycle bit
    /// (Linux `trb_to_noop`): how cancelled or aborted TRBs are removed
    /// from the controller's path without moving the dequeue pointer.
    #[inline]
    pub fn to_noop<H: Barrier + ?Sized>(&mut self, hal: &H, i: u32, noop_type: TrbType) {
        if self.index.is_link(i) {
            return;
        }
        let trb = self.read_trb(i).to_noop(noop_type);
        self.write_trb(hal, i, trb);
    }

    /// Reset to the initial state: zeroed TRBs, fresh links, cycle 1. For
    /// re-initialising after a controller reset.
    pub fn reset(&mut self) {
        self.buf.zero(0, self.buf.len());
        self.buf.sync_for_device(0, self.buf.len());
        self.index.reset();
        self.write_links();
    }
}

/// A TD being built: see [`TrbRing::begin_td`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TdStart {
    /// Slot of the first TRB.
    pub first: u32,
    /// Cycle state the first TRB must end up with.
    pub cycle: bool,
    pending: bool,
    #[doc(hidden)]
    control: u32,
}

impl TdStart {
    /// Has the first TRB been pushed yet?
    #[inline(always)]
    #[must_use]
    pub const fn started(&self) -> bool {
        !self.pending
    }
}

impl Default for TdStart {
    fn default() -> Self {
        Self {
            first: 0,
            cycle: true,
            pending: true,
            control: 0,
        }
    }
}

/// Consumer of an event ring (spec 4.9.4; Linux `inc_deq` for `TYPE_EVENT`).
///
/// Event rings have no Link TRBs: the segments listed in the ERST are
/// consumed in order and the Consumer Cycle State flips when the last
/// segment wraps to the first. All segments live in one buffer here, each
/// `trbs_per_segment` long; the matching [`ErstEntry`](crate::wire::ErstEntry)s
/// come from [`EventRing::erst_entries`].
#[derive(Debug)]
pub struct EventRing<D> {
    buf: D,
    per_segment: u32,
    segments: u32,
    dequeue: u32,
    cycle: bool,
}

impl<D: DmaBuffer> EventRing<D> {
    /// Give the memory back (once the interrupter is unprogrammed).
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.buf
    }
    /// Build over `buf` (64-byte aligned, a whole number of segments of
    /// `trbs_per_segment` TRBs, each in `16..=4096`). The buffer is zeroed.
    pub fn new(mut buf: D, trbs_per_segment: u32) -> Result<Self> {
        let seg_bytes = trbs_per_segment as usize * Trb::SIZE;
        if !(16..=4096).contains(&trbs_per_segment) || !buf.len().is_multiple_of(seg_bytes) {
            return Err(Invalid::RingGeometry { trbs_per_segment }.into());
        }
        crate::mem::check_buffer(&buf, seg_bytes)?;
        let segments = (buf.len() / seg_bytes) as u32;
        buf.zero(0, buf.len());
        // Cleaned to memory, so no dirty line can later be written back
        // over an event the controller wrote.
        buf.sync_for_device(0, buf.len());
        Ok(Self {
            buf,
            per_segment: trbs_per_segment,
            segments,
            dequeue: 0,
            cycle: true,
        })
    }

    /// Number of segments (ERST entries).
    #[inline(always)]
    #[must_use]
    pub const fn segments(&self) -> u32 {
        self.segments
    }
    /// TRBs per segment.
    #[inline(always)]
    #[must_use]
    pub const fn per_segment(&self) -> u32 {
        self.per_segment
    }
    /// The ERST entries describing this ring, in segment order.
    #[inline]
    pub fn erst_entries(&self) -> impl Iterator<Item = crate::wire::ErstEntry> + '_ {
        (0..self.segments).map(move |s| crate::wire::ErstEntry {
            base: self
                .buf
                .bus_addr_at(s as usize * self.per_segment as usize * Trb::SIZE)
                .0,
            size: self.per_segment as u16,
        })
    }
    /// Bus address of the dequeue slot (what ERDP is written with).
    #[inline(always)]
    #[must_use]
    pub fn dequeue_addr(&self) -> BusAddr {
        self.buf.bus_addr_at(self.dequeue as usize * Trb::SIZE)
    }
    /// Segment index of the dequeue slot (ERDP.DESI).
    #[inline(always)]
    #[must_use]
    pub const fn dequeue_segment(&self) -> u32 {
        self.dequeue / self.per_segment
    }
    /// Consumer Cycle State.
    #[inline(always)]
    #[must_use]
    pub const fn cycle(&self) -> bool {
        self.cycle
    }
    /// Global dequeue index.
    #[inline(always)]
    #[must_use]
    pub const fn dequeue(&self) -> u32 {
        self.dequeue
    }

    /// Is there an unconsumed event at the dequeue slot? One 32-bit load
    /// and a compare (Linux `unhandled_event_trb`).
    #[inline(always)]
    #[must_use]
    pub fn has_event(&self) -> bool {
        let off = self.dequeue as usize * Trb::SIZE + 12;
        self.buf.sync_for_cpu(off, 4);
        (self.buf.read_u32_le(off) & 1 != 0) == self.cycle
    }

    /// Read the event at the dequeue slot if the controller has written it.
    /// The caller issues `Fence::DmaRead` between seeing the cycle bit and
    /// trusting the rest (Linux `rmb()` in `xhci_handle_event_trb`); this
    /// method reads the control dword first and the rest after, so a caller
    /// that wants the fence uses [`EventRing::has_event`] then
    /// [`EventRing::read_dequeue`].
    #[inline]
    #[must_use]
    pub fn peek(&self) -> Option<Trb> {
        if self.has_event() {
            Some(self.read_dequeue())
        } else {
            None
        }
    }

    /// Read the TRB at the dequeue slot regardless of its cycle bit.
    #[inline]
    #[must_use]
    pub fn read_dequeue(&self) -> Trb {
        let off = self.dequeue as usize * Trb::SIZE;
        self.buf.sync_for_cpu(off, Trb::SIZE);
        Trb::new(
            self.buf.read_u32_le(off),
            self.buf.read_u32_le(off + 4),
            self.buf.read_u32_le(off + 8),
            self.buf.read_u32_le(off + 12),
        )
    }

    /// Consume the dequeue slot. Wrapping from the last slot of the last
    /// segment to slot 0 flips the cycle state.
    #[inline(always)]
    pub fn advance(&mut self) {
        self.dequeue += 1;
        if self.dequeue == self.segments * self.per_segment {
            self.dequeue = 0;
            self.cycle = !self.cycle;
        }
    }

    /// Back to the initial state (zeroed, dequeue 0, cycle 1).
    pub fn reset(&mut self) {
        self.buf.zero(0, self.buf.len());
        self.buf.sync_for_device(0, self.buf.len());
        self.dequeue = 0;
        self.cycle = true;
    }

    /// The backing buffer.
    #[inline(always)]
    #[must_use]
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// Mutable access to the buffer (a device model in a test or bench
    /// writes events through this).
    #[inline(always)]
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn hal() -> NopHal<ArrayMmio<1>, HostDma<Vec<u8>>> {
        NopHal::new()
    }

    /// A model: the sequence of non-link slots in ring order.
    fn nonlink_order(segs: u32, per: u32) -> Vec<u32> {
        (0..segs * per).filter(|i| i % per != per - 1).collect()
    }

    proptest! {
        #[test]
        fn index_push_never_lands_on_link_and_counts(segs in 1u32..5, per in 2u32..9, pushes in 0u32..64) {
            let mut r = RingIndex::new(segs, per);
            let order = nonlink_order(segs, per);
            let cap = r.capacity();
            prop_assert_eq!(cap, order.len() as u32);
            let mut expected_cycle = true;
            for n in 0..pushes {
                let before_free = r.free();
                let res = r.push();
                if n >= cap - 1 {
                    prop_assert!(res.is_none());
                    prop_assert_eq!(r.free(), 0);
                    continue;
                }
                let (slot, link) = res.unwrap();
                prop_assert_eq!(slot, order[n as usize]);
                prop_assert!(!r.is_link(slot));
                prop_assert!(!r.is_link(r.enqueue()));
                prop_assert_eq!(r.free(), before_free - 1);
                prop_assert_eq!(r.used(), n + 1);
                // Stepping over the toggle link flips the cycle.
                if let Some(l) = link {
                    prop_assert!(r.is_link(l));
                    if r.is_toggle_link(l) { expected_cycle = !expected_cycle; }
                }
                prop_assert_eq!(r.cycle(), expected_cycle);
                prop_assert_eq!(r.free() + r.used(), cap - 1);
            }
        }

        #[test]
        fn index_retire_frees(segs in 1u32..5, per in 2u32..9, pushes in 1u32..64, retire in 0u32..64) {
            let mut r = RingIndex::new(segs, per);
            let cap = r.capacity();
            let n = pushes.min(cap - 1);
            let mut slots = Vec::new();
            for _ in 0..n { slots.push(r.push().unwrap().0); }
            let k = retire.min(n);
            if k > 0 {
                prop_assert!(r.retire_through(slots[k as usize - 1]));
                prop_assert_eq!(r.used(), n - k);
                prop_assert_eq!(r.dequeue(), if k == n { r.enqueue() } else { slots[k as usize] });
            }
            // Links are rejected.
            prop_assert!(!r.retire_through(per - 1));
            prop_assert!(!r.set_dequeue(r.total()));
        }

        #[test]
        fn distance_matches_walk(segs in 1u32..5, per in 2u32..9, from in 0u32..64, to in 0u32..64) {
            let r = RingIndex::new(segs, per);
            let total = r.total();
            let from = from % total;
            let to = to % total;
            let mut i = from;
            let mut n = 0;
            while i != to { if !r.is_link(i) { n += 1; } i = (i + 1) % total; }
            prop_assert_eq!(r.distance(from, to), n);
        }

        #[test]
        fn event_ring_wraps_and_toggles(segs in 1u32..4, steps in 0u32..200) {
            let per = 16u32;
            let buf = HostDma::new(vec![0u8; (segs * per) as usize * 16], BusAddr(0x1000));
            let mut e = EventRing::new(buf, per).unwrap();
            prop_assert_eq!(e.erst_entries().count() as u32, segs);
            for n in 0..steps {
                let total = segs * per;
                prop_assert_eq!(e.dequeue(), n % total);
                prop_assert_eq!(e.cycle(), (n / total).is_multiple_of(2));
                prop_assert_eq!(e.dequeue_segment(), (n % total) / per);
                prop_assert_eq!(e.dequeue_addr(), BusAddr(0x1000 + u64::from(n % total) * 16));
                e.advance();
            }
        }
    }

    #[test]
    fn trb_ring_links_and_cycle() {
        let buf = HostDma::new(vec![0u8; 4 * 16 * 2], BusAddr(0x4000));
        let mut r = TrbRing::new(buf, 4, false).unwrap();
        let hal = hal();
        assert_eq!(r.index().segments(), 2);
        // Links point to the next segment, last one toggles.
        let l0 = Link::decode(&r.read_trb(3));
        assert_eq!(l0.segment, 0x4040);
        assert!(!l0.toggle_cycle);
        let l1 = Link::decode(&r.read_trb(7));
        assert_eq!(l1.segment, 0x4000);
        assert!(l1.toggle_cycle);
        assert!(!r.read_trb(3).cycle());
        // Capacity 6, one kept free.
        assert_eq!(r.free(), 5);
        let t = Trb::new(1, 2, 3, TrbType::NoOpCommand.control());
        for i in 0..3 {
            let s = r.push(&hal, t).unwrap();
            assert_eq!(s, i);
            assert!(r.read_trb(s).cycle());
        }
        // Passed link 3: it is now owned (cycle 1) and unchained.
        assert!(r.read_trb(3).cycle());
        assert!(!r.read_trb(3).chain());
        assert_eq!(r.enqueue_addr(), BusAddr(0x4040));
        // Two more fill segment 1 up to the reserved slot; the toggle link is
        // not reached yet.
        assert!(r.cycle());
        r.push(&hal, t.with_chain(true)).unwrap();
        r.push(&hal, t.with_chain(true)).unwrap();
        assert_eq!(r.free(), 0);
        assert!(r.push(&hal, t).is_err());
        assert!(!r.read_trb(7).cycle());
        // Retire the first three: dequeue skips the link.
        assert!(r.retire_through(2));
        assert_eq!(r.index().dequeue(), 4);
        assert_eq!(r.free(), 3);
        // The next push lands on slot 6 and steps over the toggle link: the
        // link is handed over chained (the TRB was chained) and the cycle
        // state flips; enqueue wraps to slot 0.
        assert_eq!(r.push(&hal, t.with_chain(true)).unwrap(), 6);
        assert!(r.read_trb(7).cycle());
        assert!(r.read_trb(7).chain());
        assert!(!r.cycle());
        assert_eq!(r.index().enqueue(), 0);
    }

    #[test]
    #[allow(clippy::many_single_char_names)]
    fn td_commit_flips_first_cycle() {
        let buf = HostDma::new(vec![0u8; 8 * 16], BusAddr(0x4000));
        let mut r = TrbRing::new(buf, 8, false).unwrap();
        let hal = hal();
        let t = Trb::new(0, 0, 0, TrbType::Normal.control());
        let mut td = r.begin_td(3).unwrap();
        let a = r.push_td_trb(&hal, &mut td, t.with_chain(true)).unwrap();
        let b = r.push_td_trb(&hal, &mut td, t.with_chain(true)).unwrap();
        let c = r.push_td_trb(&hal, &mut td, t).unwrap();
        assert!(!r.read_trb(a).cycle());
        assert!(r.read_trb(b).cycle());
        assert!(r.read_trb(c).cycle());
        r.commit(&hal, &td);
        assert!(r.read_trb(a).cycle());
        assert!(r.read_trb(a).chain());
        assert!(r.begin_td(5).is_err());
        r.to_noop(&hal, b, TrbType::NoOp);
        assert_eq!(r.read_trb(b).trb_type(), Some(TrbType::NoOp));
        assert!(r.read_trb(b).cycle());
        assert_eq!(r.index_of(BusAddr(0x4020)), Some(2));
        assert_eq!(r.index_of(BusAddr(0x4021)), None);
        assert_eq!(r.index_of(BusAddr(0x3000)), None);
        assert_eq!(r.index_of(BusAddr(0x4080)), None);
    }

    #[test]
    fn rejects_bad_geometry() {
        assert!(TrbRing::new(HostDma::new(vec![0u8; 100], BusAddr(0x4000)), 4, false).is_err());
        assert!(TrbRing::new(HostDma::new(vec![0u8; 64], BusAddr(0x4010)), 4, false).is_err());
        assert!(EventRing::new(HostDma::new(vec![0u8; 64], BusAddr(0x4000)), 4).is_err());
    }
}
