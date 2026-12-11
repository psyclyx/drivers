//! The transmit data path: a descriptor ring over `DmaBuffer` filled from
//! caller-provided segments, handed to the device with `DescOwn` and kicked
//! with `TxPoll.NPQ` (Linux `rtl8169_start_xmit()`, `rtl8169_tx_map()`,
//! `rtl8169_xmit_frags()`, `rtl8169_doorbell()`, `rtl_tx()`,
//! `rtl8169_unmap_tx_skb()`, `rtl_tx_slots_avail()`).
//!
//! The r8169 ring has no size register: the device wraps when it meets a
//! descriptor with `RingEnd`, so every write to the last slot carries it.
//! The device owns a descriptor from the moment `DescOwn` is set until it
//! clears it; `TxPoll` is only "look at the ring now". So the ring is a
//! [`hw::DescRing`] whose doorbell is a poll kick
//! ([`DescRing::ring_doorbell_with`]) rather than a tail index.
//!
//! Everything here is synchronous, `#[inline]`, never waits, never formats.
//! The caller owns the frame buffers: it maps them, hands in bus addresses,
//! and keeps the [`TxHandle`] each transmit returns until
//! [`TxQueue::reclaim`] says the device has released those descriptors.
//!
//! ## Memory ordering
//!
//! `enqueue` writes every descriptor, issues [`Fence::DmaWrite`] (Linux
//! `dma_wmb()`, "Force memory writes to complete before releasing
//! descriptor") and only then sets `DescOwn | FirstFrag` on the first one;
//! [`ring_doorbell`](TxQueue::ring_doorbell) fences again before the
//! `TxPoll` store (`writel()`'s barrier). [`reclaim`](TxQueue::reclaim)
//! issues [`Fence::DmaRead`] after seeing `DescOwn` clear.

use hw::{Barrier, BusAddr, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Slot};

pub use hw::Segment;

use crate::chip::Chip;
use crate::error::{Error, Invalid};
use crate::regs::{TX_POLL, TX_POLL_8125, TX_POLL_8125_NPQ, TxPoll};
use crate::wire::tx::{LEN_MASK, TxDesc, TxOpts, tx_opts1};
use crate::wire::{DESC_SHIFT, DESC_SIZE, OPTS1_OFFSET, RING_ALIGN, desc};

/// `R8169_TX_STOP_THRS`: `MAX_SKB_FRAGS + 1`; Linux stops the queue when
/// fewer slots than this are free.
pub const STOP_THRESHOLD: u32 = 17 + 1;
/// `R8169_TX_START_THRS`: `2 * R8169_TX_STOP_THRS`; it restarts the queue
/// when this many are free.
pub const START_THRESHOLD: u32 = 2 * STOP_THRESHOLD;
/// The smallest ring a [`hw::Ring`] can be.
pub const MIN_RING: u32 = 2;

/// What a transmit used, kept by the caller until reclaimed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxHandle {
    /// First descriptor (`FirstFrag`).
    pub first: Slot,
    /// Last descriptor (`LastFrag`).
    pub last: Slot,
    /// Descriptors used (one per segment).
    pub count: u32,
}

/// Why a transmit was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxError {
    /// Not enough free descriptors (`rtl_tx_slots_avail()`): reclaim and
    /// retry; Linux stops the queue below [`STOP_THRESHOLD`].
    RingFull {
        /// Descriptors the frame needs.
        need: u32,
        /// Descriptors free.
        free: u32,
    },
    /// The frame or its parameters are invalid.
    Invalid(Invalid),
}

impl From<Invalid> for TxError {
    fn from(i: Invalid) -> Self {
        TxError::Invalid(i)
    }
}

impl From<TxError> for Error {
    fn from(e: TxError) -> Self {
        match e {
            TxError::RingFull { need, free } => Invalid::RingFull { need, free }.into(),
            TxError::Invalid(i) => Error::Invalid(i),
        }
    }
}

/// Which `TxPoll` register the chip has (`rtl8169_doorbell()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Doorbell {
    /// `RTL_W8(tp, TxPoll, NPQ)`.
    TxPoll8,
    /// `RTL_W16(tp, TxPoll_8125, BIT(0))`.
    TxPoll16,
}

impl Doorbell {
    /// The doorbell for `chip`.
    #[must_use]
    pub const fn for_chip(chip: &Chip) -> Self {
        if chip.is_8125() {
            Self::TxPoll16
        } else {
            Self::TxPoll8
        }
    }
}

/// A transmit descriptor ring and its poll register: a [`DescRing`] of
/// 16-byte descriptors whose doorbell is `TxPoll.NPQ`.
pub struct TxQueue<D, M> {
    ring: DescRing<D, ConstShift<DESC_SHIFT>>,
    regs: M,
    doorbell: Doorbell,
}

impl<D: DmaBuffer, M: Mmio> TxQueue<D, M> {
    /// A ring of `count` descriptors (at least 2; Linux uses
    /// [`NUM_TX_DESC`](crate::wire::NUM_TX_DESC)) over `buf` (256-byte
    /// aligned) kicked through `regs`. Zeroes the descriptors. The ring
    /// end is a descriptor bit (`RingEnd`), not a register, so any size
    /// the caller's memory holds works.
    pub fn new(buf: D, regs: M, count: u32, chip: &Chip) -> Result<Self, Error> {
        check_geometry(count)?;
        let mut ring = DescRing::new(buf, count, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        ring.zero();
        Ok(Self {
            ring,
            regs,
            doorbell: Doorbell::for_chip(chip),
        })
    }

    /// Descriptors in the ring.
    #[inline(always)]
    #[must_use]
    pub const fn count(&self) -> u32 {
        self.ring.size()
    }
    /// Bus address of descriptor 0 (`TxDescStartAddrLow/High`).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.ring.bus_addr()
    }
    /// Next descriptor to fill (`cur_tx % NUM_TX_DESC`).
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Oldest descriptor not reclaimed (`dirty_tx % NUM_TX_DESC`).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// `rtl_tx_slots_avail()` (one less than Linux: the ring keeps one slot
    /// to tell full from empty).
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Descriptors handed to the device and not reclaimed.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.ring.len()
    }
    /// Has the tail moved since the last `TxPoll` write?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.needs_doorbell()
    }
    /// `netif_subqueue_maybe_stop()`'s stop condition: fewer than
    /// [`STOP_THRESHOLD`] slots free.
    #[inline(always)]
    #[must_use]
    pub const fn should_stop(&self) -> bool {
        self.ring.free() < STOP_THRESHOLD
    }
    /// `netif_subqueue_completed_wake()`'s wake condition: at least
    /// [`START_THRESHOLD`] slots free.
    #[inline(always)]
    #[must_use]
    pub const fn should_wake(&self) -> bool {
        self.ring.free() >= START_THRESHOLD
    }
    /// The doorbell in use.
    #[inline(always)]
    #[must_use]
    pub const fn doorbell(&self) -> Doorbell {
        self.doorbell
    }

    /// Write the descriptors for one frame and hand them to the device
    /// (`rtl8169_start_xmit()` without the doorbell, Linux's `xmit_more`
    /// path). `segments` is walked twice (once to count), hence `Clone`.
    /// `opts` come from [`TxOpts::new`].
    ///
    /// Each segment is one descriptor (`rtl8169_tx_map()`): fragments are
    /// written with `DescOwn` set, the last gets `LastFrag`, the first gets
    /// `DescOwn | FirstFrag` after a [`Fence::DmaWrite`].
    #[inline]
    pub fn enqueue<B: Barrier + ?Sized, I>(
        &mut self,
        hal: &B,
        segments: I,
        opts: TxOpts,
    ) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let need = segments.clone().count() as u32;
        if need == 0 {
            return Err(Invalid::EmptyFrame.into());
        }
        let free = self.ring.free();
        if free < need {
            return Err(TxError::RingFull { need, free });
        }
        let size = self.ring.size();
        let first = self.ring.tail();
        let mut last = first;
        for (i, seg) in (0u32..).zip(segments) {
            if seg.len == 0 {
                return Err(Invalid::EmptyFrame.into());
            }
            if seg.len > LEN_MASK {
                return Err(Invalid::SegmentTooLong(seg.len).into());
            }
            // Slots were checked free above; `claim` cannot fail here.
            let slot = self.ring.claim().unwrap_or(first);
            let ring_end = slot.0 == size - 1;
            let mut opts1 = tx_opts1(opts.opts1, seg.len, ring_end, i != 0);
            if i == need - 1 {
                opts1 |= desc::LS;
            }
            let d = TxDesc {
                opts1,
                opts2: opts.opts2,
                addr: seg.addr.0,
            };
            self.ring.write(slot, &d.encode());
            last = slot;
        }
        // Force memory writes to complete before releasing descriptor.
        hal.fence(Fence::DmaWrite);
        let off = self.ring.offset(first) + OPTS1_OFFSET;
        let opts1 = self.ring.buffer().read_u32_le(off) | desc::OWN | desc::FS;
        self.ring.buffer_mut().write_u32_le(off, opts1);
        self.ring.buffer().sync_for_device(off, 4);
        Ok(TxHandle {
            first,
            last,
            count: need,
        })
    }

    /// `rtl8169_doorbell()`: [`Fence::DmaWrite`], then the one `TxPoll` store.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized>(&mut self, hal: &B) {
        let regs = &self.regs;
        let db = self.doorbell;
        self.ring.ring_doorbell_with(hal, || match db {
            Doorbell::TxPoll8 => regs.write(TX_POLL, TxPoll(0).with(TxPoll::NPQ, 1)),
            Doorbell::TxPoll16 => regs.write(TX_POLL_8125, TX_POLL_8125_NPQ),
        });
    }

    /// [`enqueue`](Self::enqueue) then [`ring_doorbell`](Self::ring_doorbell).
    #[inline]
    pub fn transmit<B: Barrier + ?Sized, I>(
        &mut self,
        hal: &B,
        segments: I,
        opts: TxOpts,
    ) -> Result<TxHandle, TxError>
    where
        I: Iterator<Item = Segment> + Clone,
    {
        let h = self.enqueue(hal, segments, opts)?;
        self.ring_doorbell(hal);
        Ok(h)
    }

    /// Has the device released every descriptor of `handle` (`DescOwn`
    /// clear on each, `rtl_tx()`'s test)? One load per descriptor, then a
    /// [`Fence::DmaRead`] if so.
    #[inline]
    #[must_use]
    pub fn is_done<B: Barrier + ?Sized>(&self, hal: &B, handle: &TxHandle) -> bool {
        let size = self.ring.size();
        let mut slot = handle.first.0;
        for _ in 0..handle.count {
            let off = self.ring.offset(Slot(slot)) + OPTS1_OFFSET;
            self.ring.buffer().sync_for_cpu(off, 4);
            if self.ring.buffer().read_u32_le(off) & desc::OWN != 0 {
                return false;
            }
            slot = if slot + 1 == size { 0 } else { slot + 1 };
        }
        hal.fence(Fence::DmaRead);
        true
    }

    /// Reclaim `handle` if the device is done with it: zero its
    /// descriptors (`rtl8169_unmap_tx_skb()`'s `memset`) and advance the
    /// head. Handles must be reclaimed in transmit order; `handle.first`
    /// must be the current head.
    #[inline]
    pub fn reclaim<B: Barrier + ?Sized>(&mut self, hal: &B, handle: &TxHandle) -> bool {
        if handle.first != self.ring.head() || !self.is_done(hal, handle) {
            return false;
        }
        for _ in 0..handle.count {
            if let Some(s) = self.ring.pop() {
                let off = self.ring.offset(s);
                self.ring.buffer_mut().zero(off, DESC_SIZE);
                self.ring.buffer().sync_for_device(off, DESC_SIZE);
            }
        }
        true
    }

    /// `rtl_tx()`'s loop body for one descriptor: if the head descriptor is
    /// released (`DescOwn` clear), zero it and advance. Returns the slot.
    /// For callers that track frames by slot rather than by handle.
    #[inline]
    pub fn reclaim_next<B: Barrier + ?Sized>(&mut self, hal: &B) -> Option<Slot> {
        if self.ring.is_empty() {
            return None;
        }
        let head = self.ring.head();
        let off = self.ring.offset(head) + OPTS1_OFFSET;
        self.ring.buffer().sync_for_cpu(off, 4);
        if self.ring.buffer().read_u32_le(off) & desc::OWN != 0 {
            return None;
        }
        hal.fence(Fence::DmaRead);
        let _ = self.ring.pop();
        let off = self.ring.offset(head);
        self.ring.buffer_mut().zero(off, DESC_SIZE);
        self.ring.buffer().sync_for_device(off, DESC_SIZE);
        Some(head)
    }

    /// The "8168 hack" of `rtl_tx()`: "TxPoll requests are lost when the Tx
    /// packets are too close. Let's kick an extra TxPoll request when a
    /// burst of start_xmit activity is detected". Call after a reclaim that
    /// freed something; kicks if descriptors are still in flight.
    #[inline]
    pub fn repoll_if_pending<B: Barrier + ?Sized>(&mut self, hal: &B) {
        if !self.ring.is_empty() {
            self.ring_doorbell(hal);
        }
    }

    /// Back to empty after a reset (`rtl8169_tx_clear()` +
    /// `rtl8169_init_ring_indexes()`): indices to 0, descriptors zeroed.
    pub fn reset(&mut self) {
        self.ring.reset();
        self.ring.zero();
    }

    /// The descriptor memory (tests, models).
    pub fn buffer(&self) -> &D {
        self.ring.buffer()
    }
    /// Mutable descriptor memory (a test device clears `DescOwn` through it).
    pub fn buffer_mut(&mut self) -> &mut D {
        self.ring.buffer_mut()
    }
    /// The register handle.
    pub fn mmio(&self) -> &M {
        &self.regs
    }
    /// Give the descriptor memory and the register handle back (the
    /// caller's teardown; Linux `dma_free_coherent()`).
    pub fn into_buffers(self) -> (D, M) {
        (self.ring.into_buffer(), self.regs)
    }
    /// Byte offset of `slot`.
    #[inline(always)]
    #[must_use]
    pub fn offset(&self, slot: Slot) -> usize {
        self.ring.offset(slot)
    }
}

/// The descriptor count a Tx or Rx ring may have.
pub(crate) const fn check_geometry(count: u32) -> Result<(), Invalid> {
    if count < MIN_RING {
        return Err(Invalid::RingSize(count));
    }
    Ok(())
}

/// Would `buf` do for a ring of `count` descriptors?
pub(crate) fn check_ring_buffer<D: DmaBuffer>(buf: &D, count: u32) -> Result<(), Invalid> {
    check_geometry(count)?;
    let need = count as usize * DESC_SIZE;
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(RING_ALIGN) {
        return Err(Invalid::BufferMisaligned { align: RING_ALIGN });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    use crate::quirks::MacVersion;

    type TestHal = NopHal<ArrayMmio<0x40>, HostDma<Vec<u8>>>;
    type Q = TxQueue<HostDma<Vec<u8>>, ArrayMmio<0x40>>;

    fn queue(count: u32, ver: MacVersion) -> Q {
        TxQueue::new(
            HostDma::new(vec![0u8; count as usize * 16], BusAddr(0x10_0000)),
            ArrayMmio::new(),
            count,
            Chip::of(ver),
        )
        .unwrap()
    }

    fn desc(q: &Q, i: u32) -> TxDesc {
        let mut d = [0u8; 16];
        q.buffer().read_bytes(i as usize * 16, &mut d);
        TxDesc::decode(&d)
    }

    #[test]
    fn rejects_bad_rings() {
        let bad = |count, len, addr| {
            Q::new(
                HostDma::new(vec![0u8; len], BusAddr(addr)),
                ArrayMmio::new(),
                count,
                Chip::of(MacVersion::V46),
            )
            .err()
            .unwrap()
        };
        assert!(matches!(
            bad(1, 4096, 0x1000),
            Error::Invalid(Invalid::RingSize(1))
        ));
        // No ceiling: the ring end is a descriptor bit, not a register.
        assert_eq!(
            Q::new(
                HostDma::new(vec![0u8; 512 * 16], BusAddr(0x1000)),
                ArrayMmio::new(),
                512,
                Chip::of(MacVersion::V46)
            )
            .unwrap()
            .count(),
            512
        );
        assert!(matches!(
            bad(64, 512, 0x1000),
            Error::Invalid(Invalid::BufferTooSmall {
                need: 1024,
                have: 512
            })
        ));
        assert!(matches!(
            bad(64, 1024, 0x1080),
            Error::Invalid(Invalid::BufferMisaligned { align: 256 })
        ));
    }

    #[test]
    fn frame_fills_descriptors_like_rtl8169_start_xmit() {
        let hal = TestHal::new();
        let mut q = queue(4, MacVersion::V46);
        let segs = [
            Segment::new(BusAddr(0x2000), 100),
            Segment::new(BusAddr(0x3000), 60),
        ];
        let opts = TxOpts::new(crate::wire::tx::TxOffload::None, Some(0x0123), true).unwrap();
        let h = q.transmit(&hal, segs.iter().copied(), opts).unwrap();
        assert_eq!((h.first, h.last, h.count), (Slot(0), Slot(1), 2));
        let d0 = desc(&q, 0);
        assert!(d0.owned() && d0.first() && !d0.last() && !d0.ring_end());
        assert_eq!((d0.len(), d0.addr, d0.vlan()), (100, 0x2000, Some(0x0123)));
        let d1 = desc(&q, 1);
        assert!(d1.owned() && !d1.first() && d1.last());
        assert_eq!((d1.len(), d1.addr), (60, 0x3000));
        // NPQ was written to TxPoll (8-bit at 0x38).
        assert_eq!(q.mmio().word(0x38) & 0xff, 0x40);
        assert!(!q.needs_doorbell());
        // Not done while OWN is set; the device clears it.
        assert!(!q.reclaim(&hal, &h));
        q.buffer_mut().bytes_mut()[3] &= !0x80;
        assert!(!q.reclaim(&hal, &h), "second descriptor still owned");
        q.buffer_mut().bytes_mut()[16 + 3] &= !0x80;
        assert!(q.reclaim(&hal, &h));
        assert_eq!(q.head(), Slot(2));
        assert!(
            q.buffer().bytes()[..32].iter().all(|b| *b == 0),
            "released descriptors zeroed"
        );
        // The last slot of the ring carries RingEnd.
        let h = q
            .transmit(
                &hal,
                [Segment::new(BusAddr(0x4000), 1)].iter().copied(),
                TxOpts::default(),
            )
            .unwrap();
        assert_eq!(h.first, Slot(2));
        let h2 = q.transmit(
            &hal,
            [Segment::new(BusAddr(0x5000), 1)].iter().copied(),
            TxOpts::default(),
        );
        // Ring of 4 holds 3: slots 2 and 3 after reclaiming 0 and 1.
        let h2 = h2.unwrap();
        assert_eq!(h2.first, Slot(3));
        assert!(desc(&q, 3).ring_end() && !desc(&q, 2).ring_end());
        // The third wraps to slot 0; then the ring (one slot kept free) is full.
        let h3 = q
            .transmit(
                &hal,
                [Segment::new(BusAddr(0x5800), 1)].iter().copied(),
                TxOpts::default(),
            )
            .unwrap();
        assert_eq!(h3.first, Slot(0));
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0x6000), 1)].iter().copied(),
                TxOpts::default()
            ),
            Err(TxError::RingFull { need: 1, free: 0 })
        ));
        // reclaim_next walks one descriptor at a time, in order.
        assert_eq!(q.reclaim_next(&hal), None);
        q.buffer_mut().bytes_mut()[32 + 3] &= !0x80;
        assert_eq!(q.reclaim_next(&hal), Some(Slot(2)));
        assert_eq!(q.reclaim_next(&hal), None);
        q.repoll_if_pending(&hal);
        q.reset();
        assert_eq!((q.head(), q.tail(), q.free()), (Slot(0), Slot(0), 3));
    }

    #[test]
    fn errors_and_8125_doorbell() {
        let hal = TestHal::new();
        let mut q = queue(64, MacVersion::V63);
        assert_eq!(q.doorbell(), Doorbell::TxPoll16);
        let seg = [Segment::new(BusAddr(0x2000), 60)];
        q.transmit(&hal, seg.iter().copied(), TxOpts::default())
            .unwrap();
        assert_eq!(q.mmio().word(0x90) & 0xffff, 1);
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 0)].iter().copied(),
                TxOpts::default()
            ),
            Err(TxError::Invalid(Invalid::EmptyFrame))
        ));
        assert!(matches!(
            q.transmit(
                &hal,
                [Segment::new(BusAddr(0), 0x1_0000)].iter().copied(),
                TxOpts::default()
            ),
            Err(TxError::Invalid(Invalid::SegmentTooLong(0x1_0000)))
        ));
        assert!(matches!(
            q.transmit(&hal, core::iter::empty(), TxOpts::default()),
            Err(TxError::Invalid(Invalid::EmptyFrame))
        ));
        assert!(!q.should_stop() && q.should_wake());
        let seg = [Segment::new(BusAddr(0x2000), 1)];
        while q
            .transmit(&hal, seg.iter().copied(), TxOpts::default())
            .is_ok()
        {}
        assert!(q.should_stop() && !q.should_wake());
        assert_eq!(q.in_flight(), 63);
    }
}
