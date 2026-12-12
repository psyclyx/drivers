//! Where records go: the caller's [`Sink`], a fixed ring ([`CellRing`]),
//! a logger ([`LogSink`]), or two at once (a tuple).

use core::cell::Cell;

use hw::hal::Diag;
use hw::{Instant, Level};

use crate::record::{Dir, Record, Stamped, Tag};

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

/// How often one register (or port) was read and written, from a
/// [`Tally`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegCount {
    /// The region's tag.
    pub tag: Tag,
    /// A port (`Record::Port`) rather than a register (`Record::Mmio`).
    pub port: bool,
    /// Byte offset in the region (the port for port I/O).
    pub offset: usize,
    /// Reads of it.
    pub reads: u64,
    /// Writes to it.
    pub writes: u64,
}

impl RegCount {
    /// Reads and writes.
    #[must_use]
    pub const fn total(&self) -> u64 {
        self.reads + self.writes
    }
}

/// The table slot a register key hashes to before probing: FNV-1a over
/// the tag's bytes, the offset and the port flag. Content-hashed, so two
/// equal tags from different statics share their counts.
#[inline]
#[must_use]
pub fn bucket(tag: Tag, port: bool, offset: usize) -> u64 {
    const PRIME: u64 = 0x100_0000_01b3;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in tag.as_bytes() {
        h = (h ^ u64::from(b)).wrapping_mul(PRIME);
    }
    h = (h ^ offset as u64).wrapping_mul(PRIME);
    (h ^ u64::from(port)).wrapping_mul(PRIME)
}

/// Per-register access counts, for a whole run without keeping a trace:
/// each `Mmio`/`Port` record bumps its `(tag, offset)` counter in a fixed
/// open-addressed table of `N` slots (a power of two); other records are
/// ignored. Like [`CellRing`] it is `Cell`-based, for one context.
/// Registers past a full table are counted in
/// [`untracked`](Self::untracked).
///
/// ```
/// use hw::{ArrayMmio, Mmio};
/// use probe::{Tally, Traced};
///
/// let tally = Tally::<16>::new();
/// let regs = ArrayMmio::<64>::new();
/// let m = Traced::new(&regs, "dev0", &tally);
/// m.write32(0x14, 1);
/// m.read32(0x14);
/// m.read32(0x14);
/// let c = tally.get("dev0", false, 0x14).unwrap();
/// assert_eq!((c.reads, c.writes), (2, 1));
/// assert_eq!(tally.iter().count(), 1);
/// ```
pub struct Tally<const N: usize> {
    slots: [Cell<Option<RegCount>>; N],
    untracked: Cell<u64>,
}

impl<const N: usize> Tally<N> {
    /// An empty table.
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(N.is_power_of_two(), "Tally size must be a power of two") };
        Self {
            slots: [const { Cell::new(None) }; N],
            untracked: Cell::new(0),
        }
    }

    /// The slot holding `(tag, port, offset)`, or the empty slot it would
    /// take; `None` when the table is full without it.
    #[inline]
    fn find(&self, tag: Tag, port: bool, offset: usize) -> Option<usize> {
        let h = bucket(tag, port, offset);
        (0..N as u64)
            .map(|i| slot(h.wrapping_add(i), N))
            .find(|&s| {
                self.slots[s]
                    .get()
                    .is_none_or(|c| c.offset == offset && c.port == port && c.tag == tag)
            })
    }

    /// Count one access.
    #[inline]
    pub fn count(&self, tag: Tag, port: bool, offset: usize, dir: Dir) {
        let Some(s) = self.find(tag, port, offset) else {
            self.untracked.set(self.untracked.get() + 1);
            return;
        };
        let mut c = self.slots[s].get().unwrap_or(RegCount {
            tag,
            port,
            offset,
            reads: 0,
            writes: 0,
        });
        match dir {
            Dir::Read => c.reads += 1,
            Dir::Write => c.writes += 1,
        }
        self.slots[s].set(Some(c));
    }

    /// The counts for one register, if it was accessed.
    #[must_use]
    pub fn get(&self, tag: Tag, port: bool, offset: usize) -> Option<RegCount> {
        self.find(tag, port, offset)
            .and_then(|s| self.slots[s].get())
    }

    /// Every register accessed, in table order.
    pub fn iter(&self) -> impl Iterator<Item = RegCount> + '_ {
        self.slots.iter().filter_map(Cell::get)
    }

    /// Accesses to registers that found the table full.
    #[must_use]
    pub fn untracked(&self) -> u64 {
        self.untracked.get()
    }

    /// Forget everything.
    pub fn clear(&self) {
        for s in &self.slots {
            s.set(None);
        }
        self.untracked.set(0);
    }
}

impl<const N: usize> Default for Tally<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Sink for Tally<N> {
    #[inline]
    fn record(&self, _: Instant, r: &Record) {
        match r {
            Record::Mmio(io) => self.count(io.tag, false, io.offset, io.dir),
            Record::Port(io) => self.count(io.tag, true, io.offset, io.dir),
            _ => {}
        }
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
    use crate::record::Io;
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

    proptest! {
        /// A `Tally` agrees with a map from `(tag, port, offset)` to counts
        /// while the keys fit, and counts every access either way.
        #[test]
        fn tally_matches_a_map(
            ops in proptest::collection::vec((0usize..3, any::<bool>(), 0usize..12, any::<bool>()), 0..120)
        ) {
            use std::collections::BTreeMap;
            const TAGS: [&str; 3] = ["a", "nvme0", "x"];
            let tally = Tally::<16>::new();
            let mut model: BTreeMap<(usize, bool, usize), (u64, u64)> = BTreeMap::new();
            let mut overflow = 0u64;
            for &(t, port, offset, read) in &ops {
                let io = Io { tag: TAGS[t], dir: if read { Dir::Read } else { Dir::Write },
                    offset, width: hw::regmap::Width::W32, value: 0 };
                tally.record(Instant::ZERO, &if port { Record::Port(io) } else { Record::Mmio(io) });
                let key = (t, port, offset);
                if !model.contains_key(&key) && model.len() == 16 {
                    overflow += 1;
                    continue;
                }
                let e = model.entry(key).or_default();
                if read { e.0 += 1 } else { e.1 += 1 }
            }
            prop_assert_eq!(tally.untracked(), overflow);
            prop_assert_eq!(tally.iter().count(), model.len());
            for (&(t, port, offset), &(reads, writes)) in &model {
                let c = tally.get(TAGS[t], port, offset).unwrap();
                prop_assert_eq!((c.reads, c.writes), (reads, writes));
            }
            let total: u64 = tally.iter().map(|c| c.total()).sum::<u64>() + tally.untracked();
            prop_assert_eq!(total, ops.len() as u64);
            tally.clear();
            prop_assert_eq!(tally.iter().count(), 0);
        }
    }

    #[test]
    fn tally_ignores_other_records_and_merges_equal_tags_by_content() {
        let tally = Tally::<4>::new();
        tally.record(Instant::ZERO, &Record::Fence(Fence::Full));
        assert_eq!(tally.iter().count(), 0);
        let leaked: &'static str =
            std::boxed::Box::leak(std::string::String::from("dev").into_boxed_str());
        tally.count("dev", false, 4, Dir::Read);
        tally.count(leaked, false, 4, Dir::Write);
        let c = tally.get("dev", false, 4).unwrap();
        assert_eq!((c.reads, c.writes), (1, 1));
        assert!(tally.get("dev", true, 4).is_none());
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
