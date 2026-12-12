//! NHI DMA rings (Linux `nhi.c`: `struct tb_ring`, `ring_write_descriptors()`,
//! `tb_ring_poll()`, `__ring_notify()`): the data path.
//!
//! A [`Ring`] is one direction of one hop: a [`DescRing`] of 16-byte
//! [`Desc`]s in the caller's memory and a register handle for its
//! producer/consumer index. The host posts descriptors at the tail and
//! publishes them with one index store; the NHI marks each it is done with
//! `RING_DESC_COMPLETED`, in order, and the host reaps them from the
//! head.
//!
//! * TX: [`post`](Ring::post) a frame (bus address, length, `sof`/`eof`),
//!   [`notify`](Ring::notify), and [`poll`](Ring::poll) its completion.
//! * RX: [`post`](Ring::post) an empty buffer, [`notify`](Ring::notify),
//!   and [`poll`](Ring::poll) the frame the NHI put in it (length,
//!   `sof`/`eof`, flags).
//!
//! Payload never passes through the ring: a frame is a [`Segment`] the
//! caller owns, and a completion gives its bus address back (read from
//! the descriptor, which the NHI does not change) with the slot, so the
//! caller finds its buffer. Starting and stopping a ring programs NHI-wide
//! registers and the interrupt mask, which the [`Controller`] owns:
//! [`Controller::start_ring`](crate::ctrl::Controller::start_ring) and
//! [`stop_ring`](crate::ctrl::Controller::stop_ring).
//!
//! Linux's naming is the other way round: its `ring->head` is the next
//! descriptor to post (this ring's tail) and `ring->tail` the oldest in
//! flight (this ring's head).
//!
//! [`Controller`]: crate::ctrl::Controller

use hw::{Barrier, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Segment, Slot};

use crate::error::{Invalid, Result};
use crate::regs::{MAX_HOPS, REG_RX_RING_IDX, REG_TX_RING_IDX, RxRingIdx, TxRingIdx};
use crate::wire::desc::{DESC_SHIFT, DESC_SIZE, Desc};

/// Descriptor rings must be this aligned (the descriptors are 16 bytes;
/// Linux allocates them with `dma_alloc_coherent()`, page aligned).
pub const RING_ALIGN: u64 = 16;
/// Largest ring (the size field is 16 bits; Linux's rings are small).
pub const MAX_RING_SIZE: u32 = 4096;

/// Which way a ring moves frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dir {
    /// Host to NHI.
    Tx,
    /// NHI to host.
    Rx,
}

/// A completed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The slot it was posted in.
    pub slot: Slot,
    /// The frame's bus address, as posted.
    pub addr: hw::BusAddr,
    /// Frame length: what was sent (TX) or received (RX; 4096 is reported
    /// as 4096).
    pub len: usize,
    /// End-of-frame field (RX: the control frame type).
    pub eof: u8,
    /// Start-of-frame field.
    pub sof: u8,
    /// The descriptor flags as the NHI left them (`RING_DESC_*`).
    pub flags: u16,
}

/// The indices a ring can be rebuilt from in another context
/// ([`Ring::from_parts`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingState {
    /// Oldest descriptor in flight.
    pub head: u32,
    /// The tail last published to the NHI.
    pub rung: u32,
    /// Next descriptor to post.
    pub tail: u32,
}

/// The ring is full: nothing was posted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Full;

/// One direction of one NHI hop.
#[derive(Debug)]
pub struct Ring<M, D> {
    regs: M,
    hop: u16,
    dir: Dir,
    descs: DescRing<D, ConstShift<DESC_SHIFT>>,
    interrupt: bool,
}

impl<M: Mmio, D: DmaBuffer> Ring<M, D> {
    /// A ring of `size` descriptors over `buf` for hop `hop` in direction
    /// `dir`. Touches nothing; the ring runs once
    /// [`Controller::start_ring`](crate::ctrl::Controller::start_ring) has
    /// programmed it. `interrupt` asks for a completion interrupt per
    /// descriptor (`RING_DESC_INTERRUPT`; Linux sets it unless the ring is
    /// `RING_FLAG_NO_INTERRUPT`).
    pub fn new(regs: M, hop: u16, dir: Dir, buf: D, size: u32, interrupt: bool) -> Result<Self> {
        if !(2..=MAX_RING_SIZE).contains(&size) {
            return Err(Invalid::RingSize(size).into());
        }
        if hop as usize >= MAX_HOPS {
            return Err(Invalid::Hop(hop).into());
        }
        let descs = DescRing::new(buf, size, ConstShift::<DESC_SHIFT>, RING_ALIGN)
            .map_err(Invalid::from)?;
        Ok(Self {
            regs,
            hop,
            dir,
            descs,
            interrupt,
        })
    }

    /// The hop.
    #[inline]
    #[must_use]
    pub const fn hop(&self) -> u16 {
        self.hop
    }
    /// The direction.
    #[inline]
    #[must_use]
    pub const fn dir(&self) -> Dir {
        self.dir
    }
    /// Number of descriptors.
    #[inline]
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.descs.size()
    }
    /// Descriptors posted and not yet reaped.
    #[inline]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.descs.len()
    }
    /// Descriptors that can still be posted (`ring_full()` is `free == 0`).
    #[inline]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.descs.free()
    }
    /// Bus address of the descriptor array (what the ring base register
    /// takes).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> hw::BusAddr {
        self.descs.bus_addr()
    }
    /// The slot the next [`post`](Self::post) fills.
    #[inline]
    #[must_use]
    pub const fn next_slot(&self) -> Slot {
        self.descs.tail()
    }
    /// Are descriptors posted that the NHI has not been told about?
    #[inline]
    #[must_use]
    pub const fn notify_pending(&self) -> bool {
        self.descs.needs_doorbell()
    }

    /// Post one descriptor without telling the NHI
    /// (`ring_write_descriptors(ring, false)`, Linux `tb_ring_tx_more()`):
    /// the frame `seg` with, on a TX ring, its `sof`/`eof`. An RX buffer
    /// must hold a whole frame of the ring's frame size. Returns the slot,
    /// or [`Full`].
    #[inline]
    pub fn post(&mut self, seg: Segment, sof: u8, eof: u8) -> core::result::Result<Slot, Full> {
        let tx = match self.dir {
            Dir::Tx => Some((seg.len as u16, eof, sof)),
            Dir::Rx => None,
        };
        let d = Desc::post(seg.addr.0, tx, self.interrupt);
        self.descs.push(&d.encode()).ok_or(Full)
    }

    /// Tell the NHI about every descriptor posted since the last notify
    /// (`__ring_notify()`): [`Fence::DmaWrite`], then one store of the
    /// absolute index ("a single write covers all the descriptors posted
    /// since the previous one"). Does nothing if nothing is pending.
    #[inline]
    pub fn notify<B: Barrier + ?Sized>(&mut self, b: &B) {
        if !self.descs.needs_doorbell() {
            return;
        }
        let hop = self.hop as usize;
        let tail = self.descs.tail().0;
        let regs = &self.regs;
        match self.dir {
            // ring_iowrite_prod(): the other half is read only, so the
            // producer goes in the high half with zeroes below.
            Dir::Tx => self.descs.ring_doorbell_with(b, || {
                regs.write(
                    REG_TX_RING_IDX.at(hop, 16),
                    TxRingIdx(0).with(TxRingIdx::PROD, tail),
                );
            }),
            // ring_iowrite_cons(): likewise, the consumer in the low half.
            Dir::Rx => self.descs.ring_doorbell_with(b, || {
                regs.write(
                    REG_RX_RING_IDX.at(hop, 16),
                    RxRingIdx(0).with(RxRingIdx::CONS, tail),
                );
            }),
        };
    }

    /// [`post`](Self::post) then [`notify`](Self::notify)
    /// (`__tb_ring_enqueue(ring, frame, false)`).
    #[inline]
    pub fn send<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        seg: Segment,
        sof: u8,
        eof: u8,
    ) -> core::result::Result<Slot, Full> {
        let s = self.post(seg, sof, eof)?;
        self.notify(b);
        Ok(s)
    }

    /// Is the oldest descriptor in flight completed
    /// (`tb_ring_poll_pending()`)? Reads one dword of descriptor memory.
    #[inline]
    pub fn has_completion(&self) -> bool {
        if self.descs.is_empty() {
            return false;
        }
        let off = self.descs.offset(self.descs.head()) + 8;
        self.descs.buffer().sync_for_cpu(off, 4);
        Desc::from_word(0, self.descs.buffer().read_u32_le(off)).is_completed()
    }

    /// Reap the oldest descriptor if the NHI has completed it
    /// (`tb_ring_poll()`): ownership check on the flags, then
    /// [`Fence::DmaRead`] before the rest is read (Linux's descriptor
    /// reads after the completed bit rely on the coherent mapping; a weakly
    /// ordered reader needs the `dma_rmb()`).
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Completion> {
        if !self.has_completion() {
            return None;
        }
        b.fence(Fence::DmaRead);
        let slot = self.descs.head();
        let off = self.descs.offset(slot);
        let buf = self.descs.buffer();
        buf.sync_for_cpu(off, DESC_SIZE);
        let mut raw = [0u8; DESC_SIZE];
        buf.read_bytes(off, &mut raw);
        let d = Desc::decode(&raw);
        let _ = self.descs.pop();
        Some(Completion {
            slot,
            addr: hw::BusAddr(d.phys),
            len: d.bytes(),
            eof: d.eof,
            sof: d.sof,
            flags: d.flags,
        })
    }

    /// Back to empty, indices only: what a stopped ring keeps (its memory is
    /// zeroed again when it is started).
    pub fn rewind(&mut self) {
        self.descs.reset();
    }

    /// Back to empty with every descriptor zeroed (published with
    /// `sync_for_device`; the caller fences before the NHI may look, as
    /// `start_ring` does).
    pub fn reset(&mut self) {
        self.descs.reset();
        self.descs.zero();
    }

    /// The indices ([`RingState`]).
    #[must_use]
    pub const fn state(&self) -> RingState {
        RingState {
            head: self.descs.head().0,
            rung: self.descs.rung_tail().0,
            tail: self.descs.tail().0,
        }
    }

    /// Rebuild a ring from its memory and the [`RingState`] it reported
    /// in another context. Touches nothing.
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        regs: M,
        hop: u16,
        dir: Dir,
        buf: D,
        size: u32,
        interrupt: bool,
        state: RingState,
    ) -> Result<Self> {
        let mut r = Self::new(regs, hop, dir, buf, size, interrupt)?;
        if !r.descs.restore(state.head, state.rung, state.tail) {
            return Err(Invalid::State.into());
        }
        Ok(r)
    }

    /// Give the descriptor memory back.
    pub fn into_buffer(self) -> D {
        self.descs.into_buffer()
    }
}

impl<M, D> Ring<M, D> {
    /// Does the ring ask for a completion interrupt per descriptor?
    #[must_use]
    pub const fn interrupts(&self) -> bool {
        self.interrupt
    }
}

/// The bit of a ring in the interrupt registers (`ring_interrupt_index()`):
/// TX rings first, then RX rings at `hop_count + hop`.
#[inline]
#[must_use]
pub const fn interrupt_index(hop: u16, dir: Dir, hop_count: u16) -> u32 {
    match dir {
        Dir::Tx => hop as u32,
        Dir::Rx => hop as u32 + hop_count as u32,
    }
}

/// Where an interrupt index's vector lives in `REG_INT_VEC_ALLOC_BASE`:
/// `(register index, bit shift)`, four bits per index, eight per
/// register (`ring_interrupt_active()`'s `step`/`shift`, with `step` in
/// registers rather than bytes).
#[inline]
#[must_use]
pub const fn ivr_slot(index: u32) -> (usize, u32) {
    (
        (index / crate::regs::REG_INT_VEC_ALLOC_REGS) as usize,
        index % crate::regs::REG_INT_VEC_ALLOC_REGS * crate::regs::REG_INT_VEC_ALLOC_BITS,
    )
}

/// The throttling register value for an interval in ns
/// (`ring_interrupt_active()`: "Throttling is specified in 256ns
/// increments", `DIV_ROUND_UP(interval_nsec, 256)` masked to 16 bits).
#[inline]
#[must_use]
pub const fn throttle(interval_ns: u32) -> u32 {
    interval_ns.div_ceil(256) & crate::regs::REG_INT_THROTTLING_RATE_INTERVAL_MASK
}

/// Dword registers of notify bits for `hop_count` hops
/// (`RING_NOTIFY_REG_COUNT`).
#[inline]
#[must_use]
pub const fn notify_regs(hop_count: u16) -> usize {
    (3 * hop_count as usize).div_ceil(32)
}

/// Dword registers of interrupt-enable bits for `hop_count` hops
/// (`RING_INTERRUPT_REG_COUNT`).
#[inline]
#[must_use]
pub const fn interrupt_regs(hop_count: u16) -> usize {
    (2 * hop_count as usize).div_ceil(32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, BusAddr, NopHal};
    use proptest::prelude::*;

    #[test]
    fn index_math_is_linuxs() {
        assert_eq!(interrupt_index(3, Dir::Rx, 12), 15);
        assert_eq!(ivr_slot(15), (1, 28));
        assert_eq!(ivr_slot(0), (0, 0));
        assert_eq!(throttle(128_000), 500);
        assert_eq!(throttle(1), 1);
        assert_eq!(throttle(0), 0);
        assert_eq!((notify_regs(12), interrupt_regs(12)), (2, 1));
        assert_eq!((notify_regs(21), interrupt_regs(21)), (2, 2));
    }

    #[test]
    fn tx_post_notify_poll() {
        let regs = ArrayMmio::<0x2100>::new();
        let mut r = Ring::new(
            &regs,
            1,
            Dir::Tx,
            HostDma::new([0u8; 64], BusAddr(0x1000)),
            4,
            true,
        )
        .unwrap();
        let hal = NopHal::new();
        let s = r.post(Segment::new(BusAddr(0x9000), 12), 2, 2).unwrap();
        assert!(r.notify_pending());
        r.notify(&hal);
        assert!(!r.notify_pending());
        assert_eq!(regs.read32(0x18) >> 16, 1);
        assert_eq!(r.poll(&hal), None);
        // The NHI completes it.
        let off = 8 + 16 * s.0 as usize;
        let mut buf = r.into_buffer();
        let w = buf.read_u32_le(off) | u32::from(crate::wire::desc::RING_DESC_COMPLETED) << 20;
        buf.write_u32_le(off, w);
        let mut r = Ring::from_parts(
            &regs,
            1,
            Dir::Tx,
            buf,
            4,
            true,
            RingState {
                head: 0,
                rung: 1,
                tail: 1,
            },
        )
        .unwrap();
        let c = r.poll(&hal).unwrap();
        assert_eq!(
            (c.slot, c.addr, c.len, c.eof, c.sof),
            (s, BusAddr(0x9000), 12, 2, 2)
        );
        assert_eq!(r.in_flight(), 0);
    }

    proptest! {
        #[test]
        fn interrupt_bits_are_distinct(hop_count in 1u16..=64, a in 0u16..64, b in 0u16..64) {
            prop_assume!(a < hop_count && b < hop_count);
            let ta = interrupt_index(a, Dir::Tx, hop_count);
            let rb = interrupt_index(b, Dir::Rx, hop_count);
            prop_assert_ne!(ta, rb);
            prop_assert!((rb as usize) < interrupt_regs(hop_count) * 32);
            let (reg, shift) = ivr_slot(rb);
            prop_assert!(shift <= 28);
            prop_assert_eq!(reg as u32 * 8 + shift / 4, rb);
        }
    }
}
