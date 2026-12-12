//! Ring arithmetic over bus addresses, as Linux's `struct mhi_ring` keeps
//! it: the read and write pointers are addresses inside `[base, base +
//! len)`, stepping by one 16-byte element and wrapping to `base`
//! (`mhi_add_ring_element()`, `mhi_del_ring_element()`,
//! `get_nr_avail_ring_elements()`, `mhi_is_ring_full()`,
//! `is_valid_ring_ptr()`, `mhi_to_virtual()`).
//!
//! `rp == wp` is empty; the ring holds at most `elements - 1` entries.
//! Every operation is pure and proved by Kani (`src/proofs.rs`) for small
//! rings at arbitrary bases.

use crate::wire::ELEMENT_SIZE;

const EL: u64 = ELEMENT_SIZE as u64;

/// A ring of `elements` 16-byte elements at bus address `base`, with the
/// host's read and write pointers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MhiRing {
    base: u64,
    len: u64,
    rp: u64,
    wp: u64,
}

/// Bytes a ring of `elements` occupies.
#[must_use]
pub const fn ring_bytes(elements: u32) -> usize {
    elements as usize * ELEMENT_SIZE
}

/// The alignment `mhi_alloc_aligned_ring()` gives a ring of `elements`:
/// its length rounded up to a power of two.
#[must_use]
pub const fn ring_align(elements: u32) -> u64 {
    let len = elements as u64 * EL;
    if len <= 1 { 1 } else { len.next_power_of_two() }
}

impl MhiRing {
    /// An empty ring. `None` if it has fewer than two elements, its base
    /// is not element-aligned, or it would wrap the address space.
    #[must_use]
    pub const fn new(base: u64, elements: u32) -> Option<Self> {
        if elements < 2 || !base.is_multiple_of(EL) {
            return None;
        }
        let len = elements as u64 * EL;
        if base.checked_add(len).is_none() {
            return None;
        }
        Some(Self {
            base,
            len,
            rp: base,
            wp: base,
        })
    }

    /// The base bus address (`iommu_base`).
    #[inline(always)]
    #[must_use]
    pub const fn base(&self) -> u64 {
        self.base
    }
    /// Length in bytes.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> u64 {
        self.len
    }
    /// Number of elements.
    #[inline(always)]
    #[must_use]
    pub const fn elements(&self) -> u32 {
        (self.len / EL) as u32
    }
    /// The read pointer.
    #[inline(always)]
    #[must_use]
    pub const fn rp(&self) -> u64 {
        self.rp
    }
    /// The write pointer.
    #[inline(always)]
    #[must_use]
    pub const fn wp(&self) -> u64 {
        self.wp
    }
    /// Is it empty (`rp == wp`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.rp == self.wp
    }

    /// The element after `addr`, wrapping (`addr` must be valid).
    #[inline(always)]
    #[must_use]
    pub const fn next(&self, addr: u64) -> u64 {
        let n = addr + EL;
        if n >= self.base + self.len {
            self.base
        } else {
            n
        }
    }
    /// `is_valid_ring_ptr()`: inside the ring and element-aligned.
    #[inline(always)]
    #[must_use]
    pub const fn is_valid_ptr(&self, addr: u64) -> bool {
        addr >= self.base && addr < self.base + self.len && (addr - self.base).is_multiple_of(EL)
    }
    /// The element index of a valid `addr`.
    #[inline(always)]
    #[must_use]
    pub const fn index_of(&self, addr: u64) -> u32 {
        ((addr - self.base) / EL) as u32
    }
    /// The byte offset in the ring buffer of a valid `addr`.
    #[inline(always)]
    #[must_use]
    pub const fn offset_of(&self, addr: u64) -> usize {
        (addr - self.base) as usize
    }
    /// The address of element `index` (`index < elements`).
    #[inline(always)]
    #[must_use]
    pub const fn addr_of(&self, index: u32) -> u64 {
        self.base + index as u64 * EL
    }

    /// `get_nr_avail_ring_elements()`: elements the producer may still add.
    #[inline(always)]
    #[must_use]
    pub const fn avail(&self) -> u32 {
        let n = if self.wp < self.rp {
            (self.rp - self.wp) / EL
        } else {
            (self.rp - self.base) / EL + (self.base + self.len - self.wp) / EL
        };
        (n - 1) as u32
    }
    /// Elements between `rp` and `wp` (in flight).
    #[inline(always)]
    #[must_use]
    pub const fn used(&self) -> u32 {
        let n = if self.wp >= self.rp {
            self.wp - self.rp
        } else {
            self.len - (self.rp - self.wp)
        };
        (n / EL) as u32
    }
    /// Elements from valid `from` forward to valid `to`, wrapping.
    #[inline(always)]
    #[must_use]
    pub const fn distance(&self, from: u64, to: u64) -> u32 {
        let n = if to >= from {
            to - from
        } else {
            self.len - (from - to)
        };
        (n / EL) as u32
    }
    /// `mhi_is_ring_full()`: adding one more would make `wp` meet `rp`.
    #[inline(always)]
    #[must_use]
    pub const fn is_full(&self) -> bool {
        self.next(self.wp) == self.rp
    }

    /// `mhi_add_ring_element()`: advance `wp`.
    #[inline(always)]
    pub const fn add(&mut self) {
        self.wp = self.next(self.wp);
    }
    /// `mhi_del_ring_element()`: advance `rp`.
    #[inline(always)]
    pub const fn del(&mut self) {
        self.rp = self.next(self.rp);
    }
    /// Set `wp` to the last element (`base + len - el_size`): an event
    /// ring handed wholly to the device (`mhi_ready_state_transition()`).
    #[inline(always)]
    pub const fn fill(&mut self) {
        self.wp = self.base + self.len - EL;
    }
    /// Back to empty at the base.
    #[inline(always)]
    pub const fn reset(&mut self) {
        self.rp = self.base;
        self.wp = self.base;
    }
    /// Put the pointers back as [`rp`](Self::rp) and [`wp`](Self::wp)
    /// reported them. `false` (unchanged) unless both are valid.
    #[must_use]
    pub const fn restore(&mut self, rp: u64, wp: u64) -> bool {
        if !self.is_valid_ptr(rp) || !self.is_valid_ptr(wp) {
            return false;
        }
        self.rp = rp;
        self.wp = wp;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        let mut r = MhiRing::new(0x1000, 4).unwrap();
        assert_eq!(r.avail(), 3);
        r.add();
        r.add();
        r.add();
        assert!(r.is_full());
        assert_eq!(r.avail(), 0);
        assert_eq!(r.wp(), 0x1030);
        r.del();
        assert_eq!(r.avail(), 1);
        r.add();
        assert_eq!(r.wp(), 0x1000);
        r.fill();
        assert_eq!(r.wp(), 0x1030);
        assert!(!r.is_valid_ptr(0x1008) && !r.is_valid_ptr(0x1040) && r.is_valid_ptr(0x1030));
        assert_eq!(ring_align(32), 512);
        assert_eq!(ring_align(24), 512);
        assert!(MhiRing::new(0x1008, 4).is_none());
        assert!(MhiRing::new(u64::MAX - 15, 4).is_none());
    }

    proptest! {
        /// A queue model: avail + used == elements - 1, full iff avail is 0,
        /// and indices match a counter model through any op sequence.
        #[test]
        fn matches_counter_model(elements in 2u32..64, base in 0u64..1 << 40, ops in proptest::collection::vec(any::<bool>(), 0..300)) {
            let base = base & !15;
            let mut r = MhiRing::new(base, elements).unwrap();
            let (mut head, mut tail, mut n) = (0u32, 0u32, 0u32);
            for add in ops {
                if add {
                    if r.is_full() { prop_assert_eq!(n, elements - 1); continue; }
                    r.add(); tail = (tail + 1) % elements; n += 1;
                } else {
                    if r.is_empty() { prop_assert_eq!(n, 0); continue; }
                    r.del(); head = (head + 1) % elements; n -= 1;
                }
                prop_assert_eq!(r.index_of(r.wp()), tail);
                prop_assert_eq!(r.index_of(r.rp()), head);
                prop_assert_eq!(r.used(), n);
                prop_assert_eq!(r.avail(), elements - 1 - n);
                prop_assert_eq!(r.is_full(), n == elements - 1);
            }
        }
    }
}
