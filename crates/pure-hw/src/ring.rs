//! Index arithmetic for circular queues shared with a device.
//!
//! Every descriptor-ring driver has the same small, easy-to-get-wrong core:
//! a producer index, a consumer index, a size, and a wrap. [`Ring`] is that
//! core as a pure value with a property-tested model. Drivers store entries
//! in a [`DmaBuffer`](crate::dma::DmaBuffer) and use the [`Slot`]s this type
//! hands out as indices into it.
//!
//! [`PhaseRing`] is the consumer side of a ring whose entries carry a phase
//! (cycle) bit that flips every wrap, the scheme NVMe completion queues and
//! xHCI rings use to mark new entries without a separate index register.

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
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::collections::VecDeque;
    use std::vec::Vec;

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
    }
}
