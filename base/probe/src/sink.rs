//! Where records go: the caller's [`Sink`], a fixed ring ([`CellRing`]),
//! a logger ([`LogSink`]), or two at once (a tuple).

use core::cell::Cell;

use hw::hal::Diag;
use hw::{Instant, Level};

use crate::record::{Record, Stamped};

/// Receives every record an adapter emits.
///
/// Implemented by the caller (a per-CPU buffer, a serial port, a test's
/// `Vec`), or use [`CellRing`] / [`LogSink`]. `record` runs inline in the
/// driver's call, on its context: keep it short and never block. A tuple
/// `(A, B)` records into both.
pub trait Sink {
    /// Take one record that happened at `at`.
    fn record(&self, at: Instant, r: &Record);
}

impl<S: Sink + ?Sized> Sink for &S {
    #[inline]
    fn record(&self, at: Instant, r: &Record) {
        (**self).record(at, r);
    }
}

impl<A: Sink, B: Sink> Sink for (A, B) {
    #[inline]
    fn record(&self, at: Instant, r: &Record) {
        self.0.record(at, r);
        self.1.record(at, r);
    }
}

/// The ring slot the `n`th record (counting from 0) is stored in, for a
/// ring of `size` slots (a power of two).
#[inline(always)]
#[must_use]
pub const fn slot(n: u64, size: usize) -> usize {
    (n & (size as u64 - 1)) as usize
}

/// The sequence number of the oldest record still held after `written`
/// records went into a ring of `size` slots.
#[inline(always)]
#[must_use]
pub const fn oldest(written: u64, size: usize) -> u64 {
    written.saturating_sub(size as u64)
}

/// A ring of the last `N` records (`N` a power of two), for one context.
///
/// Lives on a stack or in a per-CPU/per-device static; `record` is two
/// `Cell` stores and an increment, no locking. It is not `Sync`: one ring
/// per context that records into it (an interrupt handler that may run
/// in the middle of a record needs its own ring, or a caller sink with
/// whatever the kernel uses for that). When full, the oldest record is
/// overwritten; [`lost`](Self::lost) says how many.
///
/// ```
/// use probe::{CellRing, Record, Sink, Stamped};
/// use hw::{Fence, Instant};
///
/// let ring = CellRing::<4>::new();
/// for _ in 0..6 {
///     ring.record(Instant::ZERO, &Record::Fence(Fence::DmaWrite));
/// }
/// assert_eq!((ring.len(), ring.lost()), (4, 2));
/// let mut buf = [Stamped::EMPTY; 4];
/// assert_eq!(ring.snapshot(&mut buf).len(), 4);
/// ```
pub struct CellRing<const N: usize> {
    slots: [Cell<Stamped>; N],
    written: Cell<u64>,
}

impl<const N: usize> CellRing<N> {
    /// An empty ring.
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(N.is_power_of_two(), "CellRing size must be a power of two") };
        Self {
            slots: [const { Cell::new(Stamped::EMPTY) }; N],
            written: Cell::new(0),
        }
    }
    /// Records currently held (at most `N`).
    #[must_use]
    pub fn len(&self) -> usize {
        (self.written.get() - oldest(self.written.get(), N)) as usize
    }
    /// Nothing recorded (since the last [`clear`](Self::clear))?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.written.get() == 0
    }
    /// Records ever written (since the last clear).
    #[must_use]
    pub fn written(&self) -> u64 {
        self.written.get()
    }
    /// Records overwritten before anyone read them.
    #[must_use]
    pub fn lost(&self) -> u64 {
        oldest(self.written.get(), N)
    }
    /// Forget everything.
    pub fn clear(&self) {
        self.written.set(0);
    }
    /// The `i`th oldest record held, if `i < len()`.
    #[must_use]
    pub fn get(&self, i: usize) -> Option<Stamped> {
        let w = self.written.get();
        let n = oldest(w, N) + i as u64;
        (n < w).then(|| self.slots[slot(n, N)].get())
    }
    /// The records held, oldest first.
    pub fn iter(&self) -> impl Iterator<Item = Stamped> + '_ {
        (0..self.len()).filter_map(|i| self.get(i))
    }
    /// Copy the newest `min(len(), out.len())` records into `out`, oldest
    /// first, and return that prefix: the slice every analyser takes.
    pub fn snapshot<'o>(&self, out: &'o mut [Stamped]) -> &'o [Stamped] {
        let n = self.len().min(out.len());
        let skip = self.len() - n;
        for (i, o) in out[..n].iter_mut().enumerate() {
            if let Some(s) = self.get(skip + i) {
                *o = s;
            }
        }
        &out[..n]
    }
}

impl<const N: usize> Default for CellRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Sink for CellRing<N> {
    #[inline]
    fn record(&self, at: Instant, r: &Record) {
        let n = self.written.get();
        self.slots[slot(n, N)].set(Stamped { at, record: *r });
        self.written.set(n + 1);
    }
}

/// Prints each record through a [`Diag`] at one level, device `"probe"`:
/// a live trace on whatever console the caller's logger writes to.
pub struct LogSink<H> {
    hal: H,
    level: Level,
}

impl<H: Diag> LogSink<H> {
    /// Log every record through `hal` at `level`.
    pub const fn new(hal: H, level: Level) -> Self {
        Self { hal, level }
    }
}

impl<H: Diag> Sink for LogSink<H> {
    fn record(&self, at: Instant, r: &Record) {
        if self.hal.log_enabled(self.level) {
            let s = Stamped { at, record: *r };
            self.hal.log(self.level, crate::DEVICE, format_args!("{s}"));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Fence;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn rec(i: u64) -> Record {
        Record::Sleep(core::time::Duration::from_nanos(i))
    }

    proptest! {
        /// The ring holds exactly the newest min(n, N) records, in order.
        #[test]
        fn ring_keeps_the_newest_in_order(n in 0u64..40) {
            let ring = CellRing::<8>::new();
            for i in 0..n {
                ring.record(Instant::from_nanos(i), &rec(i));
            }
            let want: Vec<u64> = (n.saturating_sub(8)..n).collect();
            let got: Vec<u64> = ring.iter().map(|s| s.at.as_nanos()).collect();
            prop_assert_eq!(&got, &want);
            prop_assert_eq!(ring.lost(), n.saturating_sub(8));
            let mut out = [Stamped::EMPTY; 3];
            let snap: Vec<u64> = ring.snapshot(&mut out).iter().map(|s| s.at.as_nanos()).collect();
            prop_assert_eq!(&snap[..], &want[want.len().saturating_sub(3)..]);
        }
    }

    #[test]
    fn tuple_sinks_tee() {
        let a = CellRing::<2>::new();
        let b = CellRing::<4>::new();
        (&a, &b).record(Instant::ZERO, &Record::Fence(Fence::Full));
        assert_eq!((a.len(), b.len()), (1, 1));
        a.clear();
        assert!(a.is_empty());
    }

    #[test]
    fn log_sink_formats_through_diag() {
        use core::cell::RefCell;
        use std::string::{String, ToString};
        struct L(RefCell<Vec<(&'static str, String)>>);
        impl Diag for L {
            fn log(&self, _: Level, device: &'static str, args: core::fmt::Arguments<'_>) {
                self.0.borrow_mut().push((device, args.to_string()));
            }
        }
        let l = L(RefCell::new(Vec::new()));
        LogSink::new(&l, Level::Info).record(
            Instant::from_nanos(1_500_000),
            &Record::Fence(Fence::DmaWrite),
        );
        assert_eq!(
            l.0.borrow()[0],
            ("probe", "   0.001500 fence DmaWrite".to_string())
        );
    }
}
