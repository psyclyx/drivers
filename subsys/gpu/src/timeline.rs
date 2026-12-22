//! Completion as a number that only goes up.
//!
//! A queue numbers its work. The device stores the number of the last work
//! it finished into memory. That memory is often writable by the very work
//! being tracked, is read at arbitrary moments, and holds fewer bits than
//! the count, so a raw value is a claim: [`Timeline::observe`] accepts it
//! only if it names work that was issued and is not older than what is
//! already known.
//!
//! Numbers order work within one timeline and say nothing across two. A
//! driver with a second, trusted witness of progress combines the two before
//! calling `observe`.

mod sealed {
    pub trait Sealed {}
    impl Sealed for u32 {}
    impl Sealed for u64 {}
}

/// The width of a completion value in device memory.
pub trait Counter: Copy + sealed::Sealed {
    /// The most work that can be outstanding while a stale value can still
    /// be told from a new one: half the values of the width.
    const WINDOW: u64;
    /// How far `raw` is ahead of `from`, modulo the width.
    fn ahead(raw: Self, from: u64) -> u64;
    /// The low bits of `seqno`, as the device is told to write them.
    fn truncate(seqno: u64) -> Self;
}

impl Counter for u32 {
    const WINDOW: u64 = 1 << 31;
    #[inline(always)]
    fn ahead(raw: Self, from: u64) -> u64 {
        u64::from(raw.wrapping_sub(from as u32))
    }
    #[inline(always)]
    fn truncate(seqno: u64) -> Self {
        seqno as u32
    }
}

impl Counter for u64 {
    const WINDOW: u64 = 1 << 63;
    #[inline(always)]
    fn ahead(raw: Self, from: u64) -> u64 {
        raw.wrapping_sub(from)
    }
    #[inline(always)]
    fn truncate(seqno: u64) -> Self {
        seqno
    }
}

/// A place on one timeline: done once the timeline reaches it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Point {
    /// The [`Timeline::id`] it belongs to.
    pub timeline: u32,
    /// Its number there.
    pub seqno: u64,
}

/// What a raw value turned out to be.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Observed {
    /// Work up to this number is newly known to be done.
    Advanced(u64),
    /// The value already known.
    Unchanged,
    /// Older than what is known, or never issued. Ignored.
    Implausible,
}

/// The issued and completed work of one queue. `W` is the width of the
/// value in device memory.
#[derive(Debug, Clone)]
pub struct Timeline<W> {
    id: u32,
    issued: u64,
    done: u64,
    width: core::marker::PhantomData<W>,
}

impl<W: Counter> Timeline<W> {
    /// A timeline with nothing outstanding, whose last completed number is
    /// `start`. The device memory must hold [`truncate`](Counter::truncate)
    /// of `start` before the first [`observe`](Self::observe).
    ///
    /// Pick `start` a little below a wrap of `W`, as `msm_fence.c` does, so
    /// that wrapping is ordinary and not a surprise after months.
    #[must_use]
    pub const fn new(id: u32, start: u64) -> Self {
        Self {
            id,
            issued: start,
            done: start,
            width: core::marker::PhantomData,
        }
    }

    /// A timeline in a given state.
    #[cfg(kani)]
    pub(crate) const fn at(done: u64, issued: u64) -> Self {
        Self {
            id: 0,
            issued,
            done,
            width: core::marker::PhantomData,
        }
    }

    /// The caller's name for this timeline.
    #[inline(always)]
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }
    /// The last number issued.
    #[inline(always)]
    #[must_use]
    pub const fn issued(&self) -> u64 {
        self.issued
    }
    /// The last number known to be done.
    #[inline(always)]
    #[must_use]
    pub const fn done(&self) -> u64 {
        self.done
    }
    /// Nothing outstanding?
    #[inline(always)]
    #[must_use]
    pub const fn is_idle(&self) -> bool {
        self.issued == self.done
    }

    /// Number the next piece of work. `None` while so much is outstanding
    /// that a stale value could pass for a new one.
    #[inline]
    #[must_use]
    pub fn issue(&mut self) -> Option<Point> {
        if self.issued - self.done >= W::WINDOW {
            return None;
        }
        self.issued = self.issued.checked_add(1)?;
        Some(Point {
            timeline: self.id,
            seqno: self.issued,
        })
    }

    /// Take a value read from device memory.
    #[inline]
    pub fn observe(&mut self, raw: W) -> Observed {
        match W::ahead(raw, self.done) {
            0 => Observed::Unchanged,
            n if n <= self.issued - self.done => {
                self.done += n;
                Observed::Advanced(self.done)
            }
            _ => Observed::Implausible,
        }
    }

    /// Is `point` done? `None` for a point of another timeline or one this
    /// timeline has not issued.
    #[inline]
    #[must_use]
    pub const fn is_done(&self, point: Point) -> Option<bool> {
        if point.timeline != self.id || point.seqno > self.issued {
            return None;
        }
        Some(point.seqno <= self.done)
    }

    /// Declare everything issued finished, because the queue is gone. The
    /// points become done here; that they failed is the driver's to report.
    pub const fn abandon(&mut self) {
        self.done = self.issued;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn forged_and_stale_values_are_ignored() {
        let mut t = Timeline::<u32>::new(3, 0xffff_fffe);
        let a = t.issue().unwrap();
        let b = t.issue().unwrap();
        assert_eq!((a.seqno, b.seqno), (0xffff_ffff, 0x1_0000_0000));
        // Never issued.
        assert_eq!(t.observe(1), Observed::Implausible);
        assert_eq!(t.observe(0), Observed::Advanced(b.seqno));
        // The older value turns up late.
        assert_eq!(t.observe(0xffff_ffff), Observed::Implausible);
        assert_eq!(t.is_done(a), Some(true));
        assert!(t.is_idle());
    }

    #[test]
    fn a_full_window_stops_issuing() {
        let mut t = Timeline::<u32>::new(0, 0);
        t.issued = u32::WINDOW;
        assert!(t.issue().is_none());
        assert_eq!(t.observe(1), Observed::Advanced(1));
        assert!(t.issue().is_some());
        let mut end = Timeline::<u64>::new(0, u64::MAX);
        assert!(end.issue().is_none());
    }

    proptest! {
        /// Against a plain count: any mix of true, repeated, stale and
        /// invented values.
        #[test]
        fn agrees_with_a_plain_count(
            start in prop_oneof![Just(0u64), Just(0xffff_fff0u64), any::<u32>().prop_map(u64::from)],
            ops in prop::collection::vec((0u8..4, any::<u32>()), 1..200),
        ) {
            let mut t = Timeline::<u32>::new(1, start);
            let (mut done, mut real) = (start, start);
            for (op, x) in ops {
                match op {
                    0 => prop_assert!(t.issue().is_some()),
                    1 => {
                        real += u64::from(x) % (t.issued() - real + 1);
                        t.observe(real as u32);
                        done = real;
                    }
                    2 => prop_assert_eq!(
                        t.observe(done.wrapping_sub(1 + u64::from(x % 1000)) as u32),
                        Observed::Implausible
                    ),
                    _ => prop_assert_eq!(
                        t.observe((t.issued() + 1 + u64::from(x % 1000)) as u32),
                        Observed::Implausible
                    ),
                }
                prop_assert_eq!(t.done(), done);
            }
        }
    }
}
