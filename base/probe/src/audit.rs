//! Auditors: memory-ordering and cache-maintenance mistakes, found in a
//! trace.
//!
//! Both are pure functions over `&[T: AsRecord]` returning an iterator of
//! findings (no allocation), so they run in a test, in a kernel's debug
//! shell over a captured ring, or offline. A finding names record indices;
//! print the trace around them with [`decode`](crate::decode).
//!
//! * [`fences`]: a register write that may overtake a CPU write to DMA
//!   memory, because no `Fence::DmaWrite` (or `Full`) separates them. A
//!   register the map marks `unordered` (an interrupt mask) is exempt; an
//!   offset the map does not name is assumed ordered.
//! * [`sync`]: a CPU write to DMA memory that the next write fence
//!   publishes without a `sync_for_device` covering it, and a CPU read of
//!   DMA memory the device may have written (anything the CPU did not
//!   itself write since the last register write) without a
//!   `sync_for_cpu` covering it since that register write. A transport
//!   that knows which buffer each doorbell publishes narrows the read
//!   rule to that buffer with [`Syncs::publishing`].
//!
//! On a cache-coherent machine with strongly ordered MMIO neither kind of
//! finding breaks anything; on arm64 or a non-coherent bus each one is a
//! race.

use core::fmt;

use hw::RegMap;
use hw::regmap::lookup;

use crate::record::{AsRecord, Dir, DmaOp, Io, Record};

/// Is `r` a register or port write that may publish memory (per `map`)?
fn is_doorbell(r: &Record, map: RegMap) -> bool {
    r.io().is_some_and(|io| {
        io.dir == Dir::Write && lookup(map, io.offset).is_none_or(|h| h.reg.ordered)
    })
}

/// A register write not ordered after a CPU write to DMA memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unfenced {
    /// Index of the register write.
    pub write: usize,
    /// Index of the first DMA write since the last write fence.
    pub dma: usize,
}

impl fmt::Display for Unfenced {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "register write #{} may overtake DMA write #{} (no Fence::DmaWrite between)",
            self.write, self.dma
        )
    }
}

/// Every register write that follows a DMA write with no write fence
/// between, once per unfenced batch of DMA writes.
///
/// ```
/// use hw::{BusAddr, Fence, regmap::Width};
/// use probe::{audit, Dir, Dma, DmaOp, Io, Record};
///
/// let dma = Record::Dma(Dma { tag: "sq", op: DmaOp::Write, base: BusAddr(0x1000), offset: 0, len: 64, value: None });
/// let db = Record::Mmio(Io { tag: "bar", dir: Dir::Write, offset: 0x1000, width: Width::W32, value: 1 });
/// assert_eq!(audit::fences(&[dma, db], &[]).count(), 1);
/// assert_eq!(audit::fences(&[dma, Record::Fence(Fence::DmaWrite), db], &[]).count(), 0);
/// ```
pub fn fences<T: AsRecord>(trace: &[T], map: RegMap) -> Fences<'_, T> {
    Fences {
        trace,
        map,
        at: 0,
        pending: None,
    }
}

/// The iterator [`fences`] returns.
pub struct Fences<'a, T> {
    trace: &'a [T],
    map: RegMap,
    at: usize,
    pending: Option<usize>,
}

impl<T: AsRecord> Iterator for Fences<'_, T> {
    type Item = Unfenced;
    fn next(&mut self) -> Option<Unfenced> {
        while let Some(t) = self.trace.get(self.at) {
            let i = self.at;
            self.at += 1;
            let r = t.as_record();
            if let Some(d) = r.dma() {
                if d.op == DmaOp::Write && d.len > 0 && self.pending.is_none() {
                    self.pending = Some(i);
                }
            } else if r.is_write_fence() {
                self.pending = None;
            } else if is_doorbell(&r, self.map)
                && let Some(dma) = self.pending.take()
            {
                return Some(Unfenced { write: i, dma });
            }
        }
        None
    }
}

/// A DMA range touched without the cache maintenance it needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsynced {
    /// The CPU wrote a range that the fence at `fence` publishes, but no
    /// `sync_for_device` between them covers bus address `addr`.
    Write {
        /// Index of the DMA write.
        write: usize,
        /// Index of the write fence that publishes it.
        fence: usize,
        /// First bus address not covered.
        addr: u64,
    },
    /// The CPU read bus address `addr`, which the device may have written,
    /// without a `sync_for_cpu` covering it since the last register write.
    Read {
        /// Index of the DMA read.
        read: usize,
        /// First bus address not covered.
        addr: u64,
    },
}

impl fmt::Display for Unsynced {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Unsynced::Write { write, fence, addr } => write!(
                f,
                "DMA write #{write} published by fence #{fence} without sync_for_device of {addr:#x}"
            ),
            Unsynced::Read { read, addr } => write!(
                f,
                "DMA read #{read} of {addr:#x} without sync_for_cpu since the last register write"
            ),
        }
    }
}

/// Every DMA write published without `sync_for_device` and every DMA
/// read of possibly device-written memory without `sync_for_cpu`; `map`
/// says which register writes count as doorbells (as for [`fences`]).
///
/// ```
/// use hw::{BusAddr, Fence};
/// use probe::{audit, Dma, DmaOp, Record};
///
/// let op = |op, offset, len| Record::Dma(Dma { tag: "q", op, base: BusAddr(0x1000), offset, len, value: None });
/// let fence = Record::Fence(Fence::DmaWrite);
/// let ok = [op(DmaOp::Write, 0, 64), op(DmaOp::SyncForDevice, 0, 64), fence];
/// assert_eq!(audit::sync(&ok, &[]).count(), 0);
/// let partial = [op(DmaOp::Write, 0, 64), op(DmaOp::SyncForDevice, 0, 32), fence];
/// assert_eq!(
///     audit::sync(&partial, &[]).next(),
///     Some(audit::Unsynced::Write { write: 0, fence: 2, addr: 0x1020 })
/// );
/// let stale = [op(DmaOp::Read, 0, 4)];
/// assert_eq!(audit::sync(&stale, &[]).count(), 1);
/// ```
pub fn sync<T: AsRecord>(trace: &[T], map: RegMap) -> Syncs<'_, T> {
    Syncs {
        trace,
        map,
        at: 0,
        doorbell: None,
        publishes: publishes_everything,
    }
}

/// The default publication rule: a doorbell may hand any memory to the
/// device.
fn publishes_everything(_: &Io) -> Option<(u64, u64)> {
    None
}

/// The iterator [`sync`] returns.
pub struct Syncs<'a, T, F = fn(&Io) -> Option<(u64, u64)>> {
    trace: &'a [T],
    map: RegMap,
    at: usize,
    /// Index of the last register write that may publish any memory.
    doorbell: Option<usize>,
    publishes: F,
}

impl<'a, T: AsRecord, F> Syncs<'a, T, F> {
    /// Say which memory a doorbell hands to the device: `publishes(io)`
    /// is the bus range `[start, end)` that register write publishes, or
    /// `None` for "any memory" (the default for every doorbell). A read is
    /// then checked against the last doorbell that published *its* bytes,
    /// not the last doorbell of all: the DMA API's rule is per buffer, and
    /// a transport that rings one doorbell per transfer (a USB host, a
    /// virtqueue notify carrying a descriptor address) can say which.
    ///
    /// ```
    /// use hw::{BusAddr, regmap::Width};
    /// use probe::{audit, Dir, Dma, DmaOp, Io, Record};
    ///
    /// let dma = |op, offset| Record::Dma(Dma { tag: "rx", op, base: BusAddr(0x1000), offset, len: 4, value: None });
    /// // The doorbell's value is the bus address of the transfer it starts.
    /// let ring = |addr| Record::Mmio(Io { tag: "host", dir: Dir::Write, offset: 0, width: Width::W32, value: addr });
    /// let t = [
    ///     dma(DmaOp::SyncForCpu, 0x40),   // slot B completed and synced
    ///     ring(0x1000),                   // slot A resubmitted
    ///     dma(DmaOp::Read, 0x40),         // slot B read: still synced
    /// ];
    /// assert_eq!(audit::sync(&t, &[]).count(), 1);       // per doorbell: reported
    /// let slot = |io: &Io| Some((io.value, io.value + 0x40));
    /// assert_eq!(audit::sync(&t, &[]).publishing(slot).count(), 0);
    /// ```
    pub fn publishing<G: Fn(&Io) -> Option<(u64, u64)>>(self, publishes: G) -> Syncs<'a, T, G> {
        Syncs {
            trace: self.trace,
            map: self.map,
            at: self.at,
            doorbell: self.doorbell,
            publishes,
        }
    }
}

/// The `(start, end)` bus ranges of DMA records in `trace` with an op in
/// `ops`.
fn ranges<'a, T: AsRecord>(
    trace: &'a [T],
    ops: &'a [DmaOp],
) -> impl Iterator<Item = (u64, u64)> + Clone + 'a {
    trace.iter().filter_map(move |t| {
        let r = t.as_record();
        let d = r.dma()?;
        ops.contains(&d.op).then(|| (d.addr(), d.end()))
    })
}

impl<T: AsRecord, F: Fn(&Io) -> Option<(u64, u64)>> Iterator for Syncs<'_, T, F> {
    type Item = Unsynced;
    fn next(&mut self) -> Option<Unsynced> {
        while let Some(t) = self.trace.get(self.at) {
            let i = self.at;
            self.at += 1;
            let r = t.as_record();
            if is_doorbell(&r, self.map) {
                if r.io().and_then(|io| (self.publishes)(io)).is_none() {
                    self.doorbell = Some(i);
                }
                continue;
            }
            let Some(d) = r.dma().copied() else { continue };
            if d.len == 0 {
                continue;
            }
            match d.op {
                DmaOp::Write => {
                    let Some(fence) = self.trace[i + 1..]
                        .iter()
                        .position(|t| t.as_record().is_write_fence())
                        .map(|p| p + i + 1)
                    else {
                        continue;
                    };
                    let syncs = ranges(&self.trace[i + 1..fence], &[DmaOp::SyncForDevice]);
                    if let Some(addr) = first_gap(d.addr(), d.end(), &syncs) {
                        return Some(Unsynced::Write {
                            write: i,
                            fence,
                            addr,
                        });
                    }
                }
                DmaOp::Read => {
                    // The last doorbell that may have handed these bytes
                    // to the device: one that published everything, or a
                    // later one whose range overlaps the read.
                    let all = self.doorbell.map_or(0, |b| b + 1);
                    let (lo, hi) = (d.addr(), d.end());
                    let ranged = self.trace[all..i].iter().rposition(|t| {
                        let r = t.as_record();
                        is_doorbell(&r, self.map)
                            && r.io()
                                .and_then(|io| (self.publishes)(io))
                                .is_some_and(|(s, e)| s < hi && lo < e)
                    });
                    let since = ranged.map_or(all, |p| all + p + 1);
                    let seen = ranges(&self.trace[since..i], &[DmaOp::SyncForCpu, DmaOp::Write]);
                    if let Some(addr) = first_gap(lo, hi, &seen) {
                        return Some(Unsynced::Read { read: i, addr });
                    }
                }
                DmaOp::SyncForDevice | DmaOp::SyncForCpu => {}
            }
        }
        None
    }
}

/// The first point of `lo..hi` not covered by the union of the half-open
/// `ranges`, or `None` if they cover it all.
#[must_use]
pub fn first_gap<I>(lo: u64, hi: u64, ranges: &I) -> Option<u64>
where
    I: Iterator<Item = (u64, u64)> + Clone,
{
    let mut at = lo;
    while at < hi {
        // The furthest any range containing `at` reaches; each step moves
        // `at` strictly forward, so the loop ends.
        let reach = ranges
            .clone()
            .filter(|&(s, e)| s <= at && at < e)
            .map(|(_, e)| e)
            .max();
        let Some(reach) = reach else {
            return Some(at);
        };
        at = reach;
    }
    None
}

/// Like [`first_gap`], over the union of `ranges` given as a slice.
#[must_use]
pub fn first_gap_in(lo: u64, hi: u64, ranges: &[(u64, u64)]) -> Option<u64> {
    first_gap(lo, hi, &ranges.iter().copied())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::record::{Dma, Io};
    use hw::regmap::{RegInfo, Width};
    use hw::{BusAddr, Fence};
    use proptest::prelude::*;
    use std::vec::Vec;

    proptest! {
        /// `first_gap` agrees with a bitmap model of the union.
        #[test]
        fn first_gap_matches_a_bitmap(
            lo in 0u64..64, len in 0u64..64,
            rs in proptest::collection::vec((0u64..128, 0u64..32), 0..8),
        ) {
            let hi = lo + len;
            let rs: Vec<(u64, u64)> = rs.into_iter().map(|(s, l)| (s, s + l)).collect();
            let mut covered = [false; 256];
            for &(s, e) in &rs {
                for b in s..e { covered[b as usize] = true; }
            }
            let model = (lo..hi).find(|&b| !covered[b as usize]);
            prop_assert_eq!(first_gap_in(lo, hi, &rs), model);
        }
    }

    const BASE: u64 = 0x1000;

    fn dma(op: DmaOp, offset: usize, len: usize) -> Record {
        Record::Dma(Dma {
            tag: "b",
            op,
            base: BusAddr(BASE),
            offset,
            len,
            value: None,
        })
    }
    fn wr(offset: usize) -> Record {
        Record::Mmio(Io {
            tag: "r",
            dir: Dir::Write,
            offset,
            width: Width::W32,
            value: 0,
        })
    }
    const F: Record = Record::Fence(Fence::DmaWrite);

    /// A model of the fence rule: register write `j` is flagged iff some
    /// DMA write `i < j` has no write fence in `i..j`, and no register
    /// write in `i..j` was already flagged for that batch.
    fn fence_model(t: &[Record], map: RegMap) -> Vec<Unfenced> {
        let mut out = Vec::new();
        let mut last_fence_or_flag: Option<usize> = None;
        for j in 0..t.len() {
            if !is_doorbell(&t[j], map) {
                if t[j].is_write_fence() {
                    last_fence_or_flag = Some(j);
                }
                continue;
            }
            let from = last_fence_or_flag.map_or(0, |f| f + 1);
            if let Some(i) = (from..j).find(|&i| {
                t[i].dma()
                    .is_some_and(|d| d.op == DmaOp::Write && d.len > 0)
            }) {
                out.push(Unfenced { write: j, dma: i });
                last_fence_or_flag = Some(j);
            }
        }
        out
    }

    fn arb() -> impl Strategy<Value = Record> {
        prop_oneof![
            (0usize..4, 1usize..8).prop_map(|(o, l)| dma(DmaOp::Write, o * 8, l)),
            (0usize..4, 1usize..8).prop_map(|(o, l)| dma(DmaOp::Read, o * 8, l)),
            (0usize..4, 0usize..16).prop_map(|(o, l)| dma(DmaOp::SyncForDevice, o * 8, l)),
            (0usize..4, 0usize..16).prop_map(|(o, l)| dma(DmaOp::SyncForCpu, o * 8, l)),
            Just(F),
            Just(Record::Fence(Fence::DmaRead)),
            (0usize..2).prop_map(|o| wr(o * 4)),
        ]
    }

    static MAP: &[RegInfo] = &[
        RegInfo::new("DB", 0, Width::W32, &[]),
        RegInfo::new("MASK", 4, Width::W32, &[]).unordered(),
    ];

    proptest! {
        #[test]
        fn fences_match_the_model(t in proptest::collection::vec(arb(), 0..40)) {
            prop_assert_eq!(fences(&t, MAP).collect::<Vec<_>>(), fence_model(&t, MAP));
            prop_assert_eq!(fences(&t, &[]).collect::<Vec<_>>(), fence_model(&t, &[]));
        }

        /// Byte-level model of the sync rules.
        #[test]
        fn sync_matches_a_byte_model(t in proptest::collection::vec(arb(), 0..40)) {
            let mut model = Vec::new();
            let mut doorbell: Option<usize> = None;
            for (i, r) in t.iter().enumerate() {
                if is_doorbell(r, MAP) { doorbell = Some(i); continue; }
                let Some(d) = r.dma() else { continue };
                let bytes = d.addr()..d.end();
                let covers = |op: DmaOp, from: usize, to: usize, b: u64| t[from..to].iter().any(|x| {
                    x.dma().is_some_and(|s| s.op == op && s.addr() <= b && b < s.end())
                });
                match d.op {
                    DmaOp::Write => {
                        let Some(f) = (i + 1..t.len()).find(|&k| t[k].is_write_fence()) else { continue };
                        if let Some(a) = bytes.clone().find(|&b| !covers(DmaOp::SyncForDevice, i + 1, f, b)) {
                            model.push(Unsynced::Write { write: i, fence: f, addr: a });
                        }
                    }
                    DmaOp::Read => {
                        let from = doorbell.map_or(0, |b| b + 1);
                        if let Some(a) = bytes.clone().find(|&b| {
                            !covers(DmaOp::SyncForCpu, from, i, b) && !covers(DmaOp::Write, from, i, b)
                        }) {
                            model.push(Unsynced::Read { read: i, addr: a });
                        }
                    }
                    _ => {}
                }
            }
            prop_assert_eq!(sync(&t, MAP).collect::<Vec<_>>(), model);
        }
    }

    #[test]
    fn unordered_registers_are_exempt() {
        let t = [dma(DmaOp::Write, 0, 4), wr(4), wr(0)];
        assert_eq!(
            fences(&t, MAP).collect::<Vec<_>>(),
            [Unfenced { write: 2, dma: 0 }]
        );
        assert_eq!(fences(&t, &[]).next(), Some(Unfenced { write: 1, dma: 0 }));
    }
}
