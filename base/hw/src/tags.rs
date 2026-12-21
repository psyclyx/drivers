//! Command tags as a bit set: the slot allocator AHCI command slots, UFS
//! transfer and task-management lists and MCQ queues all share.
//!
//! A controller with `n` command slots and a doorbell register holds one
//! bit per slot. [`TagSet`] is the host's half: which tags are reserved.
//! [`reserve`](TagSet::reserve) takes the lowest free one,
//! [`release`](TagSet::release) gives one back, and
//! [`drain`](TagSet::drain) hands back every reserved tag the device has
//! finished, lowest first, releasing them. What else a driver tracks per
//! tag (issued, NCQ, PIO direction) stays in its own masks.
//!
//! ```
//! use hw::tags::TagSet;
//!
//! // 8 slots; slot 0 is the reserved device-management tag.
//! let mut tags = TagSet::<u32>::with_count(8);
//! assert!(tags.reserve_tag(0));
//! assert_eq!(tags.reserve_in(!1), Some(1));
//! assert_eq!(tags.reserve_in(!1), Some(2));
//!
//! // The doorbell no longer shows tags 0 and 2: they finished.
//! let doorbell = 0b010u32;
//! let done = tags.reserved() & !doorbell;
//! assert_eq!(tags.drain(done).collect::<Vec<_>>(), [0, 2]);
//! assert_eq!(tags.reserved(), 0b010);
//! ```

use core::fmt::Debug;
use core::ops::{BitAnd, BitOr, Not};

/// An unsigned integer used as a tag mask (`u8`, `u16`, `u32`, `u64`, `u128`).
pub trait Mask:
    Copy
    + Eq
    + Debug
    + Not<Output = Self>
    + BitAnd<Output = Self>
    + BitOr<Output = Self>
    + sealed::Sealed
{
    /// Number of tags the mask can hold.
    const BITS: u32;
    /// No tags.
    const ZERO: Self;
    /// Just tag `n` (`n < BITS`).
    fn bit(n: u32) -> Self;
    /// Tags `0..n` (`n <= BITS`).
    fn low(n: u32) -> Self;
    /// The lowest tag in the mask (`BITS` if empty).
    fn lowest(self) -> u32;
    /// The number of tags in the mask.
    fn count(self) -> u32;
}

mod sealed {
    pub trait Sealed {}
}

macro_rules! impl_mask {
    ($($t:ty),*) => {$(
        impl sealed::Sealed for $t {}
        impl Mask for $t {
            const BITS: u32 = <$t>::BITS;
            const ZERO: Self = 0;
            #[inline(always)]
            fn bit(n: u32) -> Self { 1 << n }
            #[inline(always)]
            fn low(n: u32) -> Self { if n >= Self::BITS { !0 } else { (1 << n) - 1 } }
            #[inline(always)]
            fn lowest(self) -> u32 { self.trailing_zeros() }
            #[inline(always)]
            fn count(self) -> u32 { self.count_ones() }
        }
    )*};
}
impl_mask!(u8, u16, u32, u64, u128);

/// The reserved tags out of a fixed set of usable ones.
///
/// Invariant: `reserved ⊆ usable`. Every method is a few bit operations
/// and inlines into the caller's submit or completion path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TagSet<T: Mask = u32> {
    usable: T,
    reserved: T,
}

impl<T: Mask> TagSet<T> {
    /// Tags `0..n` usable (the controller's `NCS`/`NUTRS`), none reserved.
    /// `n` beyond the mask width means every tag.
    #[inline]
    #[must_use]
    pub fn with_count(n: u32) -> Self {
        Self::with_usable(T::low(n))
    }

    /// Exactly the tags in `usable`, none reserved.
    #[inline]
    #[must_use]
    pub fn with_usable(usable: T) -> Self {
        Self {
            usable,
            reserved: T::ZERO,
        }
    }

    /// The usable tags.
    #[inline(always)]
    pub fn usable(&self) -> T {
        self.usable
    }
    /// The reserved tags.
    #[inline(always)]
    pub fn reserved(&self) -> T {
        self.reserved
    }
    /// The usable tags not reserved.
    #[inline(always)]
    pub fn free(&self) -> T {
        self.usable & !self.reserved
    }
    /// How many tags are reserved.
    #[inline(always)]
    pub fn len(&self) -> u32 {
        self.reserved.count()
    }
    /// Is no tag reserved?
    #[inline(always)]
    pub fn is_empty(&self) -> bool {
        self.reserved == T::ZERO
    }
    /// Is every usable tag reserved?
    #[inline(always)]
    pub fn is_full(&self) -> bool {
        self.free() == T::ZERO
    }
    /// Is `tag` reserved?
    #[inline(always)]
    pub fn is_reserved(&self, tag: u8) -> bool {
        u32::from(tag) < T::BITS && self.reserved & T::bit(u32::from(tag)) != T::ZERO
    }

    /// Reserve the lowest free tag, or `None` if every usable tag is taken.
    #[inline(always)]
    pub fn reserve(&mut self) -> Option<u8> {
        self.reserve_in(!T::ZERO)
    }

    /// Reserve the lowest free tag that is also in `within` (to keep a
    /// tag aside, such as UFS's device-management tag 0: `reserve_in(!1)`).
    #[inline(always)]
    pub fn reserve_in(&mut self, within: T) -> Option<u8> {
        let free = self.free() & within;
        if free == T::ZERO {
            return None;
        }
        let tag = free.lowest();
        self.reserved = self.reserved | T::bit(tag);
        Some(tag as u8)
    }

    /// Reserve exactly `tag`. Returns `false` if it is not usable or
    /// already reserved.
    #[inline(always)]
    pub fn reserve_tag(&mut self, tag: u8) -> bool {
        if u32::from(tag) >= T::BITS {
            return false;
        }
        let b = T::bit(u32::from(tag));
        if self.free() & b == T::ZERO {
            return false;
        }
        self.reserved = self.reserved | b;
        true
    }

    /// Give `tag` back. Releasing a tag that is not reserved does nothing.
    #[inline(always)]
    pub fn release(&mut self, tag: u8) {
        if u32::from(tag) < T::BITS {
            self.release_mask(T::bit(u32::from(tag)));
        }
    }

    /// Give back every tag in `mask`.
    #[inline(always)]
    pub fn release_mask(&mut self, mask: T) {
        self.reserved = self.reserved & !mask;
    }

    /// Release every reserved tag and return them (after the engine was
    /// stopped, to fail or retry what was in flight).
    #[inline]
    pub fn take_all(&mut self) -> T {
        let r = self.reserved;
        self.reserved = T::ZERO;
        r
    }

    /// Release the reserved tags in `done` and iterate over them, lowest
    /// first. Tags in `done` that are not reserved are ignored (a spurious
    /// completion bit cannot free a slot twice).
    #[inline]
    pub fn drain(&mut self, done: T) -> Drain<T> {
        let done = done & self.reserved;
        self.release_mask(done);
        Drain(done)
    }
}

#[cfg(kani)]
impl<T: Mask> TagSet<T> {
    /// Any state satisfying the invariant (`reserved` is clipped to `usable`).
    pub(crate) fn from_raw(usable: T, reserved: T) -> Self {
        Self {
            usable,
            reserved: reserved & usable,
        }
    }
}

/// The tags of a mask, lowest first. From [`TagSet::drain`] or
/// [`Drain::of`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Drain<T: Mask>(T);

impl<T: Mask> Drain<T> {
    /// Iterate over the tags in `mask` without touching any set.
    #[inline]
    pub fn of(mask: T) -> Self {
        Self(mask)
    }
    /// The tags not yet yielded.
    #[inline]
    pub fn remaining(&self) -> T {
        self.0
    }
}

impl<T: Mask> Iterator for Drain<T> {
    type Item = u8;
    #[inline(always)]
    fn next(&mut self) -> Option<u8> {
        if self.0 == T::ZERO {
            return None;
        }
        let tag = self.0.lowest();
        self.0 = self.0 & !T::bit(tag);
        Some(tag as u8)
    }
    #[inline]
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.0.count() as usize;
        (n, Some(n))
    }
}

impl<T: Mask> ExactSizeIterator for Drain<T> {}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn reserve_until_full_then_release() {
        let mut t = TagSet::<u32>::with_count(3);
        assert_eq!(
            (t.reserve(), t.reserve(), t.reserve(), t.reserve()),
            (Some(0), Some(1), Some(2), None)
        );
        assert!(t.is_full() && t.len() == 3);
        t.release(1);
        assert_eq!(t.reserve(), Some(1));
        t.release(40);
        assert!(!t.reserve_tag(3) && !t.reserve_tag(1) && !t.reserve_tag(200));
        assert_eq!(t.take_all(), 0b111);
        assert!(t.is_empty());
    }

    #[test]
    fn full_width_masks() {
        let mut t = TagSet::<u64>::with_count(64);
        assert_eq!(t.usable(), u64::MAX);
        assert!(t.reserve_tag(63));
        assert!(t.is_reserved(63) && !t.is_reserved(64));
        assert_eq!(t.drain(1 << 63 | 1).collect::<Vec<_>>(), [63]);

        let mut wide = TagSet::<u128>::with_count(128);
        assert_eq!(wide.usable(), u128::MAX);
        assert!(wide.reserve_tag(127));
        assert!(wide.reserve_tag(63));
        assert_eq!(wide.reserve_in(u128::MAX << 64), Some(64));
        assert!(!wide.reserve_tag(128));
        assert_eq!(wide.drain(u128::MAX).collect::<Vec<_>>(), [63, 64, 127]);
    }

    /// The model: a sorted list of reserved tags below `n`.
    #[derive(Debug, Clone)]
    enum Op {
        Reserve,
        ReserveIn(u32),
        ReserveTag(u8),
        Release(u8),
        Drain(u32),
    }
    fn op() -> impl Strategy<Value = Op> {
        prop_oneof![
            Just(Op::Reserve),
            any::<u32>().prop_map(Op::ReserveIn),
            (0u8..40).prop_map(Op::ReserveTag),
            (0u8..40).prop_map(Op::Release),
            any::<u32>().prop_map(Op::Drain),
        ]
    }

    proptest! {
        #[test]
        fn matches_a_list_model(n in 0u32..=32, ops in proptest::collection::vec(op(), 0..64)) {
            let mut t = TagSet::<u32>::with_count(n);
            let mut model: Vec<u8> = Vec::new();
            let lowest_free = |m: &Vec<u8>, within: u32| {
                (0..n as u8).find(|x| !m.contains(x) && within & (1 << x) != 0)
            };
            for op in ops {
                match op {
                    Op::Reserve => {
                        let want = lowest_free(&model, u32::MAX);
                        prop_assert_eq!(t.reserve(), want);
                        model.extend(want);
                    }
                    Op::ReserveIn(w) => {
                        let want = lowest_free(&model, w);
                        prop_assert_eq!(t.reserve_in(w), want);
                        model.extend(want);
                    }
                    Op::ReserveTag(x) => {
                        let ok = u32::from(x) < n && !model.contains(&x);
                        prop_assert_eq!(t.reserve_tag(x), ok);
                        if ok { model.push(x); }
                    }
                    Op::Release(x) => {
                        t.release(x);
                        model.retain(|y| *y != x);
                    }
                    Op::Drain(done) => {
                        let mut want: Vec<u8> =
                            model.iter().copied().filter(|x| done & (1 << x) != 0).collect();
                        want.sort_unstable();
                        prop_assert_eq!(t.drain(done).collect::<Vec<_>>(), want.clone());
                        model.retain(|x| !want.contains(x));
                    }
                }
                model.sort_unstable();
                let mask = model.iter().fold(0u32, |m, x| m | 1 << x);
                prop_assert_eq!(t.reserved(), mask);
                prop_assert_eq!(t.reserved() & !t.usable(), 0);
                prop_assert_eq!(t.len() as usize, model.len());
            }
        }
    }
}
