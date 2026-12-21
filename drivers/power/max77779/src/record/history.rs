//! EEPROM cell history and learned capacity loss.
//! linux: google_battery.c batt_history_data_work and maxfg_common.c
//! maxfg_get_fade_rate. Storage layout and pack identity belong to the host.

use crate::{Invalid, Result, gauge::cycle_count, health::History};
use hw::{Diag, Sleep};
use nvmem::{Reader, Writer};

/// Size of one CLHI entry in the HIST array.
pub const BYTES: usize = 12;

/// Buckets of whole cycles in consecutive EEPROM records.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Layout {
    start: u32,
    records: u16,
    interval: u16,
}

impl Layout {
    /// Address the first byte, the record count and the number of cycles
    /// represented by each record. Zero disables collection in the host.
    #[must_use]
    pub const fn new(start: u32, records: u16, interval: u16) -> Option<Self> {
        if records == 0
            || interval == 0
            || start
                .checked_add(records as u32 * BYTES as u32 - 1)
                .is_none()
        {
            return None;
        }
        Some(Self {
            start,
            records,
            interval,
        })
    }

    fn index(self, cycles: u16) -> u16 {
        cycles / self.interval
    }

    /// EEPROM position for this cycle. The final bucket keeps updating
    /// after the array fills. Earlier entries are never wrapped over.
    #[must_use]
    pub fn offset(self, cycles: u16) -> u32 {
        self.address(self.index(cycles).min(self.records - 1))
    }

    fn address(self, index: u16) -> u32 {
        self.start + u32::from(index) * BYTES as u32
    }

    /// Recent records in newest-first order. The initial window needs
    /// `depth` complete intervals. The gauge adds two extra samples only
    /// once the untruncated index exceeds `depth + 2`.
    pub fn window(self, cycles: u16, depth: u8) -> Result<Window> {
        if depth == 0 {
            return Err(Invalid::Range.into());
        }
        let idx = self.index(cycles);
        let mut count = u16::from(depth);
        if idx < count {
            return Ok(Window {
                layout: self,
                first: 0,
                left: 0,
            });
        }
        if idx > count + 2 {
            count += 2;
        }
        // The Linux loop discards one sample for each step past the
        // last writable bucket, retaining at least the newest one.
        let last = idx.min(self.records - 1);
        count = count.saturating_sub(idx - last).max(1);
        Ok(Window {
            layout: self,
            first: last + 1 - count,
            left: count,
        })
    }
}

/// Exact bounded range for one capacity-fade calculation.
#[derive(Debug, Clone)]
pub struct Window {
    layout: Layout,
    first: u16,
    left: u16,
}
impl Iterator for Window {
    type Item = u32;
    fn next(&mut self) -> Option<u32> {
        self.left = self.left.checked_sub(1)?;
        Some(self.layout.address(self.first + self.left))
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.left);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Window {}
impl core::iter::FusedIterator for Window {}

/// Loss as signed whole percentages of gauge design capacity. Negative
/// values describe capacities above design. Zero samples means that the
/// first full history window has not yet elapsed.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Fade {
    /// FullCapNom loss.
    pub nominal: i8,
    /// FullCapRep loss.
    pub reported: i8,
    /// Accepted records before dropping the extreme values.
    pub samples: u16,
}

#[derive(Default, Debug, Clone, Copy)]
struct Series {
    sum: u32,
    low: u16,
    high: u16,
}

impl Series {
    fn add(&mut self, sample: u16, first: bool) {
        self.sum += u32::from(sample);
        if first || sample < self.low {
            self.low = sample;
        }
        self.high = self.high.max(sample);
    }
    fn loss(self, n: u16) -> i8 {
        let (sum, count) = if n > 2 {
            (self.sum - u32::from(self.low) - u32::from(self.high), n - 2)
        } else {
            (self.sum, n)
        };
        // Ten bits, in eighths of one percent. The quotient is at most 127.
        100 - (sum / (8 * u32::from(count))) as i8
    }
}

fn capacities(record: &[u8; BYTES]) -> Result<(u16, u16)> {
    let fields = u32::from_le_bytes([record[5], record[6], record[7], record[8]]);
    let nominal = (fields & 1023) as u16;
    let reported = ((fields >> 10) & 1023) as u16;
    // A learned full capacity is not a state of charge. A zero value
    // makes the vendor minimum sentinel ambiguous and can bias the mean.
    if nominal == 0 || reported == 0 {
        return Err(Invalid::Record.into());
    }
    Ok((nominal, reported))
}

/// Streaming decoder for the two ten-bit CLHI capacity fields.
/// Feed one [Layout::window] and discard the accumulator on a read error.
#[derive(Debug, Default)]
pub struct Filter {
    nominal: Series,
    reported: Series,
    accepted: u16,
}
impl Filter {
    /// Ignore an erased compensation pair. Reject a zero learned full
    /// capacity in either channel. A single update covers at
    /// most 255 requested entries plus two extra for outlier removal.
    pub fn push(&mut self, record: &[u8; BYTES]) -> Result<()> {
        if record[..4] == [0xff; 4] {
            return Ok(());
        }
        if self.accepted >= u16::from(u8::MAX) + 2 {
            return Err(Invalid::Range.into());
        }
        let (nominal, reported) = capacities(record)?;
        self.nominal.add(nominal, self.accepted == 0);
        self.reported.add(reported, self.accepted == 0);
        self.accepted += 1;
        Ok(())
    }
    /// Trim each series independently and then take the mean. An
    /// entirely erased window has no estimate.
    pub fn finish(self) -> Result<Fade> {
        let n = self.accepted;
        if n == 0 {
            return Err(Invalid::Record.into());
        }
        Ok(Fade {
            nominal: self.nominal.loss(n),
            reported: self.reported.loss(n),
            samples: n,
        })
    }
}

#[derive(Debug)]
struct Pending {
    cycles: u16,
    bytes: [u8; BYTES],
}

/// Verified history for a single battery. Keep the instance across
/// interrupted EEPROM transfers. A corrected or replaced cycle counter
/// requires a newly qualified log.
#[derive(Debug)]
pub struct Log {
    layout: Layout,
    saved: Option<u16>,
    pending: Option<Pending>,
}

impl Log {
    /// Supply the most recent independently verified whole cycle, if any.
    /// The CLHI record itself contains neither a cycle number nor a checksum.
    #[must_use]
    pub const fn new(layout: Layout, saved: Option<u16>) -> Self {
        Self {
            layout,
            saved,
            pending: None,
        }
    }
    /// Last whole cycle confirmed by readback, or provided at attach.
    #[must_use]
    pub const fn saved(&self) -> Option<u16> {
        self.saved
    }
    /// A staged record must be verified before this history can be used.
    #[must_use]
    pub const fn dirty(&self) -> bool {
        self.pending.is_some()
    }

    /// Freeze the first observation for a new whole cycle. A duplicate
    /// or zero cycle needs no update. Reject a backward count.
    pub fn stage(&mut self, sample: &History) -> Result<bool> {
        if self.dirty() {
            return Err(Invalid::State.into());
        }
        let learned = sample.learned;
        if learned.cycles == u16::MAX || (learned.tempco == u16::MAX && learned.rcomp0 == u16::MAX)
        {
            return Err(Invalid::Record.into());
        }
        let cycles = cycle_count(learned.cycles);
        if self.saved.is_some_and(|n| cycles < n) {
            return Err(Invalid::Record.into());
        }
        if cycles == 0 || self.saved == Some(cycles) {
            return Ok(false);
        }
        let bytes = sample.record()?;
        capacities(&bytes)?;
        self.pending = Some(Pending { cycles, bytes });
        Ok(true)
    }

    /// Write the exact staged record, then verify it before advancing
    /// the cycle. On interruption, recover the provider and retry. Clear
    /// the gauge extrema only after this step succeeds.
    pub async fn flush<B: ?Sized, H: Sleep + Diag + ?Sized, N: Writer<B> + ?Sized>(
        &mut self,
        n: &mut N,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(entry) = &self.pending {
            super::store(n, b, h, self.layout.offset(entry.cycles), entry.bytes).await?;
            self.saved = Some(entry.cycles);
            self.pending = None;
        }
        Ok(())
    }

    /// Read the latest stable window. This uses the saved cycle index,
    /// which may extend beyond the physical history after storage fills.
    pub async fn fade<B: ?Sized, H: Sleep + Diag + ?Sized, N: Reader<B> + ?Sized>(
        &self,
        n: &mut N,
        b: &mut B,
        h: &H,
        depth: u8,
    ) -> Result<Fade> {
        if self.dirty() {
            return Err(Invalid::State.into());
        }
        let window = self
            .layout
            .window(self.saved.ok_or(Invalid::State)?, depth)?;
        if window.len() == 0 {
            return Ok(Fade::default());
        }
        let mut filter = Filter::default();
        for offset in window {
            let mut bytes = [0; BYTES];
            n.read_at(b, h, offset, &mut bytes)
                .await
                .map_err(super::storage)?;
            filter.push(&bytes)?;
        }
        filter.finish()
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    #[kani::proof]
    fn history_window_in_range() {
        let base: u32 = kani::any();
        let n: u16 = kani::any();
        // Every possible quotient cycles / interval is covered with
        // interval one. The window calculation uses only the quotient.
        let Some(l) = Layout::new(base, n, 1) else {
            return;
        };
        let cycle: u16 = kani::any();
        let depth: u8 = kani::any();
        if let Ok(mut window) = l.window(cycle, depth) {
            assert!(window.len() <= usize::from(depth) + 2);
            assert!(window.len() <= usize::from(n));
            if let Some(at) = window.next() {
                assert_eq!(at, l.offset(cycle));
                assert!(at >= base && at <= u32::MAX - 11);
                assert!(window.first < l.records);
            } else {
                assert!(l.index(cycle) < u16::from(depth));
            }
        } else {
            assert_eq!(depth, 0);
        }
    }

    #[kani::proof]
    fn history_trim_three() {
        let mut series = Series::default();
        let (a, b, c): (u16, u16, u16) = kani::any();
        kani::assume(a <= 1023 && b <= 1023 && c <= 1023);
        series.add(a, true);
        series.add(b, false);
        series.add(c, false);
        let median = a.min(b).max(a.max(b).min(c));
        assert_eq!(series.loss(3), 100 - (median / 8) as i8);
    }
}
