//! Counters over a trace: register traffic, fences, DMA, time slept, and
//! per wait label how often it ran, how long it took and how close it
//! came to its bound.
//!
//! "Per operation" is a sub-slice: count the records between two indices
//! (`Counters::of(&t[start..end])`), for instance between two lifecycle
//! transitions ([`query::find`](crate::query::find) on `Record::Entered`).
//!
//! ```
//! use core::time::Duration;
//! use hw::{Bound, Fence, event::Outcome};
//! use probe::{Record, metrics::Counters};
//!
//! let waited = |ms| Record::Waited {
//!     device: "nvme", what: "Ready",
//!     bound: Bound::new(Duration::from_millis(500), Duration::from_millis(1)),
//!     elapsed: Duration::from_millis(ms), outcome: Outcome::Ready,
//! };
//! let t = [waited(3), Record::Fence(Fence::DmaWrite), waited(7)];
//! let c: Counters = Counters::of(&t);
//! assert_eq!(c.fences, 1);
//! let w = c.wait("nvme", "Ready").unwrap();
//! assert_eq!((w.count, w.max, w.total), (2, Duration::from_millis(7), Duration::from_millis(10)));
//! ```

use core::fmt;
use core::time::Duration;

use hw::event::Outcome;

use crate::record::{AsRecord, Dir, DmaOp, Record};

/// Statistics for one wait label.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WaitStats {
    /// The waiting driver's `DEVICE`.
    pub device: &'static str,
    /// The wait's label.
    pub what: &'static str,
    /// Waits that ended.
    pub count: u64,
    /// Of those, how many timed out.
    pub timeouts: u64,
    /// Of those, how many found the device gone.
    pub gone: u64,
    /// Of those, how many ended on an awaited probe's own error
    /// (`hw::wait::until_async`).
    pub failed: u64,
    /// Total time waited.
    pub total: Duration,
    /// Longest single wait.
    pub max: Duration,
    /// The largest bound any of them ran under.
    pub limit: Duration,
}

impl WaitStats {
    /// The longest wait as a share of its bound, in percent (0 for an
    /// unbounded wait).
    #[must_use]
    pub fn headroom_used_pct(&self) -> u64 {
        (self.max.as_nanos() * 100)
            .checked_div(self.limit.as_nanos())
            .map_or(0, |p| p as u64)
    }
}

/// Counts over a trace. `W` is the number of distinct wait labels kept
/// (further labels are counted in `waits_untracked`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Counters<const W: usize = 16> {
    /// Register reads.
    pub mmio_reads: u64,
    /// Register writes.
    pub mmio_writes: u64,
    /// Port reads.
    pub port_reads: u64,
    /// Port writes.
    pub port_writes: u64,
    /// Fences of any kind.
    pub fences: u64,
    /// CPU writes to DMA memory.
    pub dma_writes: u64,
    /// CPU reads of DMA memory.
    pub dma_reads: u64,
    /// Bytes written to DMA memory.
    pub dma_bytes_written: u64,
    /// Bytes read from DMA memory.
    pub dma_bytes_read: u64,
    /// `sync_for_device` calls.
    pub syncs_for_device: u64,
    /// `sync_for_cpu` calls.
    pub syncs_for_cpu: u64,
    /// Sleeps.
    pub sleeps: u64,
    /// Time asked to sleep in total.
    pub slept: Duration,
    /// Lifecycle transitions.
    pub transitions: u64,
    /// Ignored failures.
    pub ignored: u64,
    /// Log lines.
    pub logs: u64,
    /// Waits whose label did not fit in the table.
    pub waits_untracked: u64,
    waits: [Option<WaitStats>; W],
}

impl<const W: usize> Default for Counters<W> {
    fn default() -> Self {
        Self {
            mmio_reads: 0,
            mmio_writes: 0,
            port_reads: 0,
            port_writes: 0,
            fences: 0,
            dma_writes: 0,
            dma_reads: 0,
            dma_bytes_written: 0,
            dma_bytes_read: 0,
            syncs_for_device: 0,
            syncs_for_cpu: 0,
            sleeps: 0,
            slept: Duration::ZERO,
            transitions: 0,
            ignored: 0,
            logs: 0,
            waits_untracked: 0,
            waits: [None; W],
        }
    }
}

impl<const W: usize> Counters<W> {
    /// Count every record of `trace`.
    #[must_use]
    pub fn of<T: AsRecord>(trace: &[T]) -> Self {
        let mut c = Self::default();
        for t in trace {
            c.add(&t.as_record());
        }
        c
    }

    /// Count one more record.
    pub fn add(&mut self, r: &Record) {
        match r {
            Record::Mmio(io) => match io.dir {
                Dir::Read => self.mmio_reads += 1,
                Dir::Write => self.mmio_writes += 1,
            },
            Record::Port(io) => match io.dir {
                Dir::Read => self.port_reads += 1,
                Dir::Write => self.port_writes += 1,
            },
            Record::Fence(_) => self.fences += 1,
            Record::Dma(d) => match d.op {
                DmaOp::Write => {
                    self.dma_writes += 1;
                    self.dma_bytes_written += d.len as u64;
                }
                DmaOp::Read => {
                    self.dma_reads += 1;
                    self.dma_bytes_read += d.len as u64;
                }
                DmaOp::SyncForDevice => self.syncs_for_device += 1,
                DmaOp::SyncForCpu => self.syncs_for_cpu += 1,
            },
            Record::Sleep(d) => {
                self.sleeps += 1;
                self.slept = self.slept.saturating_add(*d);
            }
            Record::Waited {
                device,
                what,
                bound,
                elapsed,
                outcome,
            } => self.waited(device, what, bound.limit, *elapsed, *outcome),
            Record::Entered { .. } => self.transitions += 1,
            Record::Ignored { .. } => self.ignored += 1,
            Record::Log { .. } => self.logs += 1,
        }
    }

    fn waited(
        &mut self,
        device: &'static str,
        what: &'static str,
        limit: Duration,
        elapsed: Duration,
        outcome: Outcome,
    ) {
        let slot = self
            .waits
            .iter()
            .position(|w| w.is_some_and(|w| w.device == device && w.what == what))
            .or_else(|| self.waits.iter().position(Option::is_none));
        let Some(slot) = slot else {
            self.waits_untracked += 1;
            return;
        };
        let w = self.waits[slot].get_or_insert(WaitStats {
            device,
            what,
            count: 0,
            timeouts: 0,
            gone: 0,
            failed: 0,
            total: Duration::ZERO,
            max: Duration::ZERO,
            limit: Duration::ZERO,
        });
        w.count += 1;
        match outcome {
            Outcome::TimedOut { .. } => w.timeouts += 1,
            Outcome::Gone => w.gone += 1,
            Outcome::Failed => w.failed += 1,
            Outcome::Ready => {}
        }
        w.total = w.total.saturating_add(elapsed);
        w.max = w.max.max(elapsed);
        w.limit = w.limit.max(limit);
    }

    /// Statistics per wait label, in order of first appearance.
    pub fn waits(&self) -> impl Iterator<Item = &WaitStats> {
        self.waits.iter().flatten()
    }
    /// Statistics for one wait label.
    #[must_use]
    pub fn wait(&self, device: &str, what: &str) -> Option<&WaitStats> {
        self.waits().find(|w| w.device == device && w.what == what)
    }
}

impl<const W: usize> fmt::Display for Counters<W> {
    /// A short multi-line summary.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "mmio rd {} wr {}, port in {} out {}, fences {}",
            self.mmio_reads, self.mmio_writes, self.port_reads, self.port_writes, self.fences
        )?;
        writeln!(
            f,
            "dma wr {} ({} B) rd {} ({} B), sync dev {} cpu {}",
            self.dma_writes,
            self.dma_bytes_written,
            self.dma_reads,
            self.dma_bytes_read,
            self.syncs_for_device,
            self.syncs_for_cpu
        )?;
        writeln!(
            f,
            "slept {:?} in {}, transitions {}, ignored {}, logs {}",
            self.slept, self.sleeps, self.transitions, self.ignored, self.logs
        )?;
        for w in self.waits() {
            writeln!(
                f,
                "wait {}:{} x{} total {:?} max {:?} ({}% of {:?}), {} timed out, {} gone, {} failed",
                w.device,
                w.what,
                w.count,
                w.total,
                w.max,
                w.headroom_used_pct(),
                w.limit,
                w.timeouts,
                w.gone,
                w.failed
            )?;
        }
        if self.waits_untracked > 0 {
            writeln!(f, "{} waits not tracked", self.waits_untracked)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Bound;
    use proptest::prelude::*;
    use std::vec::Vec;

    const LABELS: [&str; 3] = ["A", "B", "C"];

    fn waited(l: usize, ms: u64, out: u8) -> Record {
        Record::Waited {
            device: "d",
            what: LABELS[l],
            bound: Bound::new(Duration::from_millis(10), Duration::from_millis(1)),
            elapsed: Duration::from_millis(ms),
            outcome: match out {
                0 => Outcome::Ready,
                1 => Outcome::TimedOut { last: None },
                2 => Outcome::Gone,
                _ => Outcome::Failed,
            },
        }
    }

    proptest! {
        /// Per-label stats match a direct fold; a full table counts the
        /// rest as untracked.
        #[test]
        fn waits_match_a_fold(ws in proptest::collection::vec((0usize..3, 0u64..20, 0u8..4), 0..30)) {
            let t: Vec<Record> = ws.iter().map(|&(l, ms, o)| waited(l, ms, o)).collect();
            let c: Counters<3> = Counters::of(&t);
            for (l, name) in LABELS.iter().enumerate() {
                let mine: Vec<_> = ws.iter().filter(|w| w.0 == l).collect();
                let s = c.wait("d", name);
                prop_assert_eq!(s.map_or(0, |s| s.count), mine.len() as u64);
                if let Some(s) = s {
                    prop_assert_eq!(s.total, Duration::from_millis(mine.iter().map(|w| w.1).sum()));
                    prop_assert_eq!(s.max, Duration::from_millis(mine.iter().map(|w| w.1).max().unwrap()));
                    prop_assert_eq!(s.timeouts, mine.iter().filter(|w| w.2 == 1).count() as u64);
                    prop_assert_eq!(s.gone, mine.iter().filter(|w| w.2 == 2).count() as u64);
                    prop_assert_eq!(s.failed, mine.iter().filter(|w| w.2 == 3).count() as u64);
                }
            }
            let small: Counters<1> = Counters::of(&t);
            let first = ws.first().map(|w| w.0);
            let untracked = ws.iter().filter(|w| Some(w.0) != first).count() as u64;
            prop_assert_eq!(small.waits_untracked, untracked);
        }
    }

    #[test]
    fn summary_prints() {
        let c: Counters = Counters::of(&[waited(0, 5, 1), Record::Sleep(Duration::from_millis(2))]);
        let s = std::format!("{c}");
        assert!(s.contains("slept 2ms in 1"), "{s}");
        assert!(
            s.contains("wait d:A x1 total 5ms max 5ms (50% of 10ms), 1 timed out"),
            "{s}"
        );
    }
}
