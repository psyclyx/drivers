//! Index arithmetic for circular queues shared with a device.
//!
//! Every descriptor-ring driver has the same small, easy-to-get-wrong core:
//! a producer index, a consumer index, a size, and a wrap. [`Ring`] is that
//! core as a pure value with a property-tested model. Drivers store entries
//! in a [`DmaBuffer`] and use the [`Slot`]s this type
//! hands out as indices into it.
//!
//! [`PhaseRing`] is the consumer side of a ring whose entries carry a phase
//! (cycle) bit that flips every wrap, the scheme NVMe completion queues and
//! xHCI rings use to mark new entries without a separate index register.
//!
//! [`DescRing`] is [`Ring`] laid over a [`DmaBuffer`] of fixed-size entries
//! with a tail register: the host-produced descriptor ring of NVMe
//! submission queues and e1000e Tx/Rx rings, including the "which tail has
//! the device seen" bookkeeping and the fence-then-store doorbell.
//!
//! [`WordRing`] is the ring of a command processor, whose commands are runs
//! of words of any length.

use crate::dma::{BusAddr, DmaBuffer};
use crate::hal::{Barrier, Fence};
use crate::mmio::{Mmio, Reg};

pub mod words;
pub use words::{Batch, Word, WordRing};

/// An index into a ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct Slot(pub u32);

impl Slot {
    /// Byte offset of this slot given a fixed entry size.
    #[inline(always)]
    #[must_use]
    pub const fn offset(self, entry_size: usize) -> usize {
        self.0 as usize * entry_size
    }
}

/// A ring of `size` slots with a producer (`tail`) and consumer (`head`).
///
/// Follows the convention most devices use: `head == tail` is empty and the
/// ring holds at most `size - 1` entries, so full and empty are
/// distinguishable without a count. Indices are always `< size`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ring {
    size: u32,
    head: u32,
    tail: u32,
}

impl Ring {
    /// An empty ring of `size` slots. `size` must be at least 2.
    #[must_use]
    pub const fn new(size: u32) -> Self {
        assert!(size >= 2, "ring needs at least two slots");
        Self {
            size,
            head: 0,
            tail: 0,
        }
    }

    /// Number of slots.
    #[inline(always)]
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }
    /// Consumer index: the oldest occupied slot (if any).
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        Slot(self.head)
    }
    /// Producer index: the next slot to fill.
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        Slot(self.tail)
    }
    /// Number of occupied slots.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> u32 {
        if self.tail >= self.head {
            self.tail - self.head
        } else {
            self.size - self.head + self.tail
        }
    }
    /// Number of slots that can still be filled.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.size - 1 - self.len()
    }
    /// Is the ring empty?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.head == self.tail
    }
    /// Is the ring full (`size - 1` entries)?
    #[inline(always)]
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.next(self.tail) == self.head
    }
    /// Slots from `from` forward to `to`, wrapping (`to - from` mod
    /// `size`; both must be in range).
    #[inline(always)]
    #[must_use]
    pub const fn distance(&self, from: u32, to: u32) -> u32 {
        if to >= from {
            to - from
        } else {
            self.size - from + to
        }
    }
    /// The index after `i`, wrapping.
    #[inline(always)]
    #[must_use]
    pub const fn next(&self, i: u32) -> u32 {
        if i + 1 == self.size { 0 } else { i + 1 }
    }

    /// Claim the next slot for the producer, or `None` if full.
    #[inline(always)]
    pub fn push(&mut self) -> Option<Slot> {
        if self.is_full() {
            return None;
        }
        let s = Slot(self.tail);
        self.tail = self.next(self.tail);
        Some(s)
    }
    /// Release the oldest slot from the consumer side, or `None` if empty.
    #[inline(always)]
    pub fn pop(&mut self) -> Option<Slot> {
        if self.is_empty() {
            return None;
        }
        let s = Slot(self.head);
        self.head = self.next(self.head);
        Some(s)
    }
    /// Set the consumer index from a value the device reported.
    ///
    /// Returns `false` and leaves the ring unchanged if `head` is out of
    /// range, which a driver should treat as a device fault.
    #[inline(always)]
    #[must_use]
    pub fn set_head(&mut self, head: u32) -> bool {
        if head >= self.size {
            return false;
        }
        self.head = head;
        true
    }
    /// Set the producer index (for rings where the device produces and the
    /// driver reads the producer index from a register).
    #[inline(always)]
    #[must_use]
    pub fn set_tail(&mut self, tail: u32) -> bool {
        if tail >= self.size {
            return false;
        }
        self.tail = tail;
        true
    }
    /// Reset to empty.
    #[inline(always)]
    pub fn reset(&mut self) {
        self.head = 0;
        self.tail = 0;
    }
}

/// Consumer of a device-produced ring whose entries carry a phase bit.
///
/// The device writes entry `i` with phase `p`, where `p` flips each time the
/// device wraps. The consumer knows which phase to expect next; an entry
/// whose phase bit matches the expectation is new.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhaseRing {
    size: u32,
    head: u32,
    phase: bool,
}

impl PhaseRing {
    /// A fresh ring whose first entries will carry `initial_phase`.
    ///
    /// NVMe completion queues start with phase 1; xHCI event rings with
    /// cycle 1.
    #[must_use]
    pub const fn new(size: u32, initial_phase: bool) -> Self {
        assert!(size >= 2, "ring needs at least two slots");
        Self {
            size,
            head: 0,
            phase: initial_phase,
        }
    }
    /// Number of slots.
    #[inline(always)]
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.size
    }
    /// The slot the next new entry will appear in.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        Slot(self.head)
    }
    /// Phase bit a new entry at [`head`](Self::head) must carry.
    #[inline(always)]
    #[must_use]
    pub const fn expected_phase(&self) -> bool {
        self.phase
    }
    /// Is an entry at `head` carrying `phase` new?
    #[inline(always)]
    #[must_use]
    pub const fn is_new(&self, phase: bool) -> bool {
        phase == self.phase
    }
    /// Consume the entry at `head`, advancing and flipping phase on wrap.
    /// Returns the slot consumed.
    #[inline(always)]
    pub fn advance(&mut self) -> Slot {
        let s = Slot(self.head);
        self.head += 1;
        if self.head == self.size {
            self.head = 0;
            self.phase = !self.phase;
        }
        s
    }
    /// Reset to the initial state with `initial_phase`.
    #[inline(always)]
    pub fn reset(&mut self, initial_phase: bool) {
        self.head = 0;
        self.phase = initial_phase;
    }
    /// Put the consumer back at `head` expecting `phase` (a queue moving
    /// between contexts, from [`head`](Self::head) and
    /// [`expected_phase`](Self::expected_phase)). `false` (ring unchanged)
    /// if `head` is out of range.
    #[inline]
    #[must_use]
    pub fn restore(&mut self, head: u32, phase: bool) -> bool {
        if head >= self.size {
            return false;
        }
        self.head = head;
        self.phase = phase;
        true
    }
}

/// Why a [`DescRing`] could not be built over a buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RingError {
    /// The buffer cannot hold `size` entries.
    TooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// The buffer's bus address is not aligned as the device requires.
    Misaligned {
        /// Required alignment in bytes.
        align: u64,
    },
}

impl core::fmt::Display for RingError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::TooSmall { need, have } => {
                write!(f, "ring buffer too small: need {need} bytes, have {have}")
            }
            Self::Misaligned { align } => write!(f, "ring buffer not {align}-byte aligned"),
        }
    }
}

impl core::error::Error for RingError {}

/// A host-produced ring of fixed-size entries in a [`DmaBuffer`], consumed
/// by the device through a tail register.
///
/// The driver [`claim`](Self::claim)s a slot, [`write`](Self::write)s the
/// entry (published to the device's view of memory with `sync_for_device`),
/// and [`ring_doorbell`](Self::ring_doorbell)s: [`Fence::DmaWrite`], then
/// one 32-bit store of the tail index. The ring remembers the tail it last
/// stored so a batching caller can ask [`needs_doorbell`](Self::needs_doorbell).
/// Slots come back through [`set_head`](Self::set_head) (the device reports
/// how far it has consumed, as NVMe's `SQHD` does) or [`pop`](Self::pop)
/// (the driver observes a completion flag in the oldest entry, as e1000e's
/// `DD` bit is).
///
/// Entries are `1 << shift` bytes, so a slot's offset is a shift. The
/// shift is an [`EntryShift`]: [`ConstShift`] when the driver knows it at
/// compile time (e1000e's 16-byte descriptors), so the offset folds to a
/// constant, or [`DynShift`] when the device decides it (NVMe's 64- or
/// 128-byte SQEs, by quirk). Index arithmetic is [`Ring`]'s and is verified
/// there; this type adds the memory and the doorbell.
#[derive(Debug)]
pub struct DescRing<D, S: EntryShift = DynShift> {
    buf: D,
    ring: Ring,
    shift: S,
    rung_tail: u32,
}

/// `log2` of a [`DescRing`]'s entry size, known at compile time or not.
pub trait EntryShift: Copy {
    /// The shift.
    fn get(self) -> u8;
}

/// An entry size fixed by the driver: `1 << N` bytes, folded into every
/// offset at compile time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ConstShift<const N: u8>;

impl<const N: u8> EntryShift for ConstShift<N> {
    #[inline(always)]
    fn get(self) -> u8 {
        N
    }
}

/// An entry size decided at run time (from a capability register or a
/// quirk): `1 << self.0` bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DynShift(pub u8);

impl EntryShift for DynShift {
    #[inline(always)]
    fn get(self) -> u8 {
        self.0
    }
}

impl<D: DmaBuffer, S: EntryShift> DescRing<D, S> {
    /// A ring of `size` entries (at least 2) of `1 << shift` bytes over
    /// `buf`, whose bus address must be `align`-byte aligned.
    pub fn new(buf: D, size: u32, shift: S, align: u64) -> Result<Self, RingError> {
        let need = (size as usize) << shift.get();
        if buf.len() < need {
            return Err(RingError::TooSmall {
                need,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(align) {
            return Err(RingError::Misaligned { align });
        }
        Ok(Self {
            buf,
            ring: Ring::new(size),
            shift,
            rung_tail: 0,
        })
    }

    /// The index state.
    #[inline(always)]
    #[must_use]
    pub const fn ring(&self) -> &Ring {
        &self.ring
    }
    /// Number of slots.
    #[inline(always)]
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.ring.size()
    }
    /// `log2` of the entry size.
    #[inline(always)]
    #[must_use]
    pub fn entry_shift(&self) -> u8 {
        self.shift.get()
    }
    /// Bytes per entry.
    #[inline(always)]
    #[must_use]
    pub fn entry_size(&self) -> usize {
        1 << self.shift.get()
    }
    /// Bytes of ring memory in use (`size * entry_size`).
    #[inline(always)]
    #[must_use]
    pub fn len_bytes(&self) -> usize {
        (self.ring.size() as usize) << self.shift.get()
    }
    /// Oldest slot the device has not released.
    #[inline(always)]
    #[must_use]
    pub const fn head(&self) -> Slot {
        self.ring.head()
    }
    /// Next slot to fill.
    #[inline(always)]
    #[must_use]
    pub const fn tail(&self) -> Slot {
        self.ring.tail()
    }
    /// Entries handed to the device and not yet released.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.ring.len()
    }
    /// Slots that can still be claimed.
    #[inline(always)]
    #[must_use]
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Nothing in flight?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.ring.is_empty()
    }
    /// No slot free?
    #[inline(always)]
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.ring.is_full()
    }
    /// Bus address of entry 0 (what the device's base register takes).
    #[inline]
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// Byte offset of `slot` in the buffer.
    #[inline(always)]
    #[must_use]
    pub fn offset(&self, slot: Slot) -> usize {
        (slot.0 as usize) << self.shift.get()
    }
    /// Bus address of `slot`.
    #[inline(always)]
    #[must_use]
    pub fn addr_of(&self, slot: Slot) -> BusAddr {
        self.buf.bus_addr_at(self.offset(slot))
    }

    /// Claim the tail slot, or `None` if the ring is full. Nothing is
    /// written until [`write`](Self::write).
    #[inline(always)]
    pub fn claim(&mut self) -> Option<Slot> {
        self.ring.push()
    }
    /// Store `bytes` at the start of `slot` and make them visible to the
    /// device (`sync_for_device`). The doorbell is not rung.
    #[inline(always)]
    pub fn write(&mut self, slot: Slot, bytes: &[u8]) {
        let off = self.offset(slot);
        self.buf.write_bytes(off, bytes);
        self.buf.sync_for_device(off, bytes.len());
    }
    /// [`claim`](Self::claim) then [`write`](Self::write).
    #[inline(always)]
    pub fn push(&mut self, bytes: &[u8]) -> Option<Slot> {
        let slot = self.claim()?;
        self.write(slot, bytes);
        Some(slot)
    }

    /// Has the tail moved since the last doorbell store?
    #[inline(always)]
    #[must_use]
    pub const fn needs_doorbell(&self) -> bool {
        self.ring.tail().0 != self.rung_tail
    }
    /// The tail value last stored to the doorbell.
    #[inline(always)]
    #[must_use]
    pub const fn rung_tail(&self) -> Slot {
        Slot(self.rung_tail)
    }
    /// Publish the tail: [`Fence::DmaWrite`] (Linux `wmb()`/`writel()`
    /// ordering), then one 32-bit store of the tail index to `doorbell`.
    /// Returns the value stored, for callers that read it back.
    #[inline]
    pub fn ring_doorbell<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        hal: &B,
        mmio: &M,
        doorbell: Reg<u32>,
    ) -> u32 {
        let tail = self.ring.tail().0;
        hal.fence(Fence::DmaWrite);
        mmio.write(doorbell, tail);
        self.rung_tail = tail;
        tail
    }

    /// Publish the tail through a doorbell that is a poll kick rather than
    /// the tail index (r8169's `TxPoll.NPQ`, an 8-bit "look at the ring"
    /// store): [`Fence::DmaWrite`], then `kick()`, which the caller writes
    /// as the single store its device wants. Bookkeeping is the same as
    /// [`ring_doorbell`](Self::ring_doorbell): [`needs_doorbell`](Self::needs_doorbell)
    /// is false afterwards. Returns the tail published.
    #[inline]
    pub fn ring_doorbell_with<B: Barrier + ?Sized>(&mut self, hal: &B, kick: impl FnOnce()) -> u32 {
        let tail = self.ring.tail().0;
        hal.fence(Fence::DmaWrite);
        kick();
        self.rung_tail = tail;
        tail
    }

    /// The device reported it has consumed everything before `head`.
    /// `false` (ring unchanged) if `head` is out of range: a corrupt report.
    #[inline(always)]
    #[must_use]
    pub fn set_head(&mut self, head: u32) -> bool {
        self.ring.set_head(head)
    }
    /// Release the oldest slot (the driver saw its completion flag).
    #[inline(always)]
    pub fn pop(&mut self) -> Option<Slot> {
        self.ring.pop()
    }

    /// Back to empty with indices at 0 and no doorbell owed. Does not touch
    /// the memory; see [`zero`](Self::zero).
    #[inline]
    pub fn reset(&mut self) {
        self.ring.reset();
        self.rung_tail = 0;
    }
    /// Put the indices back as [`head`](Self::head),
    /// [`rung_tail`](Self::rung_tail) and [`tail`](Self::tail) reported
    /// them, so a queue can move between contexts (or processes) as its
    /// buffer plus three numbers. Valid when all three are in range and
    /// the rung tail lies between head and tail (it was published before
    /// the unrung entries were claimed). `false` (ring unchanged)
    /// otherwise. Touches no memory and no register.
    ///
    /// ```
    /// use hw::{BusAddr, DescRing, DynShift, dma::HostDma};
    ///
    /// let mut q = DescRing::new(HostDma::new([0u8; 64], BusAddr(0)), 4, DynShift(4), 16).unwrap();
    /// assert!(q.restore(1, 3, 0));          // head 1, doorbell at 3, one unrung entry at 3
    /// assert_eq!((q.head().0, q.rung_tail().0, q.tail().0, q.len()), (1, 3, 0, 3));
    /// assert!(q.needs_doorbell());
    /// assert!(!q.restore(2, 1, 3));         // rung tail behind the head
    /// assert_eq!(q.head().0, 1);
    /// ```
    #[must_use]
    pub fn restore(&mut self, head: u32, rung: u32, tail: u32) -> bool {
        let r = &self.ring;
        let size = r.size();
        if head >= size || rung >= size || tail >= size {
            return false;
        }
        if r.distance(head, rung) > r.distance(head, tail) {
            return false;
        }
        // In range, so neither store can fail.
        let _ = self.ring.set_head(head);
        let _ = self.ring.set_tail(tail);
        self.rung_tail = rung;
        true
    }

    /// Zero every entry and publish the zeros, so stale completion flags
    /// cannot be mistaken for new ones.
    pub fn zero(&mut self) {
        let len = self.len_bytes();
        self.buf.zero(0, len);
        self.buf.sync_for_device(0, len);
    }

    /// The buffer.
    #[inline(always)]
    pub fn buffer(&self) -> &D {
        &self.buf
    }
    /// The buffer, mutably (a device model in a test writes completions
    /// through this).
    #[inline(always)]
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.buf
    }
    /// Give the buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::array_mmio::ArrayMmio;
    use crate::dma::HostDma;
    use crate::hal::NopHal;
    use proptest::prelude::*;
    use std::collections::VecDeque;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn desc_ring_rejects_bad_buffers() {
        let small = HostDma::new(vec![0u8; 48], BusAddr(0x1000));
        assert_eq!(
            DescRing::new(small, 4, DynShift(4), 16).err(),
            Some(RingError::TooSmall { need: 64, have: 48 })
        );
        let misaligned = HostDma::new(vec![0u8; 64], BusAddr(0x1008));
        assert_eq!(
            DescRing::new(misaligned, 4, DynShift(4), 16).err(),
            Some(RingError::Misaligned { align: 16 })
        );
        let r = DescRing::new(
            HostDma::new(vec![0u8; 64], BusAddr(0x1000)),
            4,
            ConstShift::<4>,
            16,
        )
        .unwrap();
        assert_eq!((r.size(), r.entry_size(), r.len_bytes()), (4, 16, 64));
        assert_eq!(r.addr_of(Slot(3)), BusAddr(0x1030));
        assert_eq!(
            std::format!("{}", RingError::Misaligned { align: 16 }),
            "ring buffer not 16-byte aligned"
        );
    }

    #[test]
    fn desc_ring_doorbell_bookkeeping() {
        let hal = NopHal::new();
        let mmio = ArrayMmio::<2>::new();
        let db = Reg::<u32>::new(4);
        let mut r = DescRing::new(
            HostDma::new(vec![0u8; 4 * 16], BusAddr(0x1000)),
            4,
            ConstShift::<4>,
            16,
        )
        .unwrap();
        assert!(!r.needs_doorbell());
        assert_eq!(r.push(&[1, 2, 3]), Some(Slot(0)));
        assert_eq!(&r.buffer().bytes()[..4], &[1, 2, 3, 0]);
        assert!(r.needs_doorbell());
        assert_eq!(r.ring_doorbell(&hal, &mmio, db), 1);
        assert_eq!(mmio.word(4), 1);
        assert_eq!(r.rung_tail(), Slot(1));
        assert!(!r.needs_doorbell());
        assert_eq!(r.push(&[9]), Some(Slot(1)));
        assert!(r.needs_doorbell());
        // A poll-kick doorbell (r8169 TxPoll.NPQ): the store is the
        // caller's, the bookkeeping is the ring's.
        let kicked = core::cell::Cell::new(false);
        assert_eq!(r.ring_doorbell_with(&hal, || kicked.set(true)), 2);
        assert!(kicked.get());
        assert!(!r.needs_doorbell());
        assert_eq!(r.rung_tail(), Slot(2));
        assert_eq!(r.push(&[9]), Some(Slot(2)));
        assert_eq!(r.push(&[9]), None, "one slot stays free");
        assert!(r.set_head(2));
        assert!(!r.set_head(4));
        assert_eq!(r.len(), 1);
        assert_eq!(r.pop(), Some(Slot(2)));
        assert_eq!(r.pop(), None);
        r.zero();
        assert!(r.buffer().bytes().iter().all(|b| *b == 0));
        r.reset();
        assert!(!r.needs_doorbell() && r.is_empty());
        let buf = r.into_buffer();
        assert_eq!(buf.len(), 64);
    }

    #[derive(Debug, Clone)]
    enum Op {
        Push,
        Pop,
        SetHead(u32),
    }

    fn ops() -> impl Strategy<Value = Vec<Op>> {
        prop::collection::vec(
            prop_oneof![
                3 => Just(Op::Push),
                3 => Just(Op::Pop),
                1 => (0u32..300).prop_map(Op::SetHead),
            ],
            0..200,
        )
    }

    proptest! {
        /// `Ring` behaves like a bounded FIFO of slot indices in which pushes
        /// hand out consecutive wrapping indices and pops return them in order.
        #[test]
        fn matches_fifo_model(size in 2u32..64, ops in ops()) {
            let mut r = Ring::new(size);
            let mut model: VecDeque<u32> = VecDeque::new();
            let mut next_push = 0u32;
            for op in ops {
                match op {
                    Op::Push => {
                        let got = r.push();
                        if model.len() as u32 == size - 1 {
                            prop_assert_eq!(got, None);
                        } else {
                            prop_assert_eq!(got, Some(Slot(next_push)));
                            model.push_back(next_push);
                            next_push = (next_push + 1) % size;
                        }
                    }
                    Op::Pop => {
                        prop_assert_eq!(r.pop(), model.pop_front().map(Slot));
                    }
                    Op::SetHead(h) => {
                        let ok = r.set_head(h);
                        prop_assert_eq!(ok, h < size);
                        if ok {
                            // The device told us everything up to `h` is consumed.
                            // Rebuild the model: entries remaining are h..tail.
                            model.clear();
                            let mut i = h;
                            while i != next_push {
                                model.push_back(i);
                                i = (i + 1) % size;
                            }
                        }
                    }
                }
                prop_assert_eq!(r.len(), model.len() as u32);
                prop_assert_eq!(r.free() + r.len(), size - 1);
                prop_assert_eq!(r.is_empty(), model.is_empty());
                prop_assert_eq!(r.is_full(), model.len() as u32 == size - 1);
                prop_assert!(r.head().0 < size && r.tail().0 < size);
            }
        }

        /// `PhaseRing` flips phase exactly once per `size` advances and its
        /// head is the advance count modulo size.
        #[test]
        fn phase_flips_on_wrap(size in 2u32..64, initial: bool, n in 0u32..500) {
            let mut p = PhaseRing::new(size, initial);
            for i in 0..n {
                prop_assert_eq!(p.head(), Slot(i % size));
                prop_assert_eq!(p.expected_phase(), initial ^ ((i / size) % 2 == 1));
                prop_assert_eq!(p.advance(), Slot(i % size));
            }
        }

        /// `DescRing` is `Ring` plus memory: every pushed entry lands at
        /// `slot << shift` and nowhere else, pops come back in push order,
        /// and `needs_doorbell` is exactly "tail moved since the last store".
        #[test]
        fn desc_ring_matches_fifo_and_memory(size in 2u32..17, shift in 0u8..4, ops in prop::collection::vec(any::<u8>(), 0..100)) {
            let hal = NopHal::new();
            let mmio = ArrayMmio::<1>::new();
            let db = Reg::<u32>::new(0);
            let entry = 1usize << shift;
            let mut r = DescRing::new(HostDma::new(vec![0u8; size as usize * entry], BusAddr(0x4000)), size, DynShift(shift), 1).unwrap();
            let mut model: VecDeque<(u32, u8)> = VecDeque::new();
            let mut next = 0u32;
            let mut rung = 0u32;
            for op in ops {
                match op % 3 {
                    0 => {
                        let got = r.push(&[op]);
                        if model.len() as u32 == size - 1 {
                            prop_assert_eq!(got, None);
                        } else {
                            prop_assert_eq!(got, Some(Slot(next)));
                            prop_assert_eq!(r.buffer().bytes()[next as usize * entry], op);
                            model.push_back((next, op));
                            next = (next + 1) % size;
                        }
                    }
                    1 => {
                        let popped = r.pop();
                        prop_assert_eq!(popped, model.pop_front().map(|(s, _)| Slot(s)));
                    }
                    _ => {
                        let t = r.ring_doorbell(&hal, &mmio, db);
                        prop_assert_eq!(t, next);
                        prop_assert_eq!(mmio.word(0), next);
                        rung = next;
                    }
                }
                prop_assert_eq!(r.needs_doorbell(), next != rung);
                prop_assert_eq!(r.len(), model.len() as u32);
                prop_assert_eq!(r.free() + r.len(), size - 1);
                // Every live entry still holds its byte.
                for (s, b) in &model {
                    prop_assert_eq!(r.buffer().bytes()[*s as usize * entry], *b);
                }
            }
        }
    }
}
