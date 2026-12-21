//! Counter snapshots and contention group selection.
use crate::{Invalid, Result};
use hw::Instant;
/// One channel's wrapping counters.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Clock ticks.
    pub ccnt: u32,
    /// First event count.
    pub pmcnt0: u32,
    /// Busy count.
    pub pmcnt1: u32,
}

impl Counts {
    /// Interval counts, valid across one wrap within the sample.
    #[must_use]
    #[inline]
    pub const fn since(self, prior: Self) -> Self {
        Self {
            ccnt: self.ccnt.wrapping_sub(prior.ccnt),
            pmcnt0: self.pmcnt0.wrapping_sub(prior.pmcnt0),
            pmcnt1: self.pmcnt1.wrapping_sub(prior.pmcnt1),
        }
    }
}
/// Busiest channel within a group.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Channel {
    /// Global channel index.
    pub index: usize,
    /// Counts during this interval.
    pub count: Counts,
}

/// Positive group sizes, with every counter assigned exactly once.
#[must_use]
pub fn covers(group: &[usize], banks: usize) -> bool {
    banks != 0
        && !group.contains(&0)
        && group
            .iter()
            .try_fold(0usize, |total, &n| total.checked_add(n))
            == Some(banks)
}
/// Retain all three fields from the same channel. Equal PM counts
/// select the later bank. linux: exynos_read_ppc.
#[inline]
pub fn select<const G: usize>(groups: [usize; G], counts: &[Counts]) -> Result<[Channel; G]> {
    if !covers(&groups, counts.len()) {
        return Err(Invalid::Layout.into());
    }
    let mut start = 0;
    let mut out = [Channel::default(); G];
    for (slot, n) in out.iter_mut().zip(groups) {
        for (i, &count) in counts[start..start + n].iter().enumerate() {
            if slot.count.pmcnt1 <= count.pmcnt1 {
                *slot = Channel {
                    index: start + i,
                    count,
                };
            }
        }
        start += n;
    }
    Ok(out)
}
/// One bank-wide capture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample<const N: usize, const G: usize> {
    /// Local timestamp at freeze.
    pub end: Instant,
    /// Time since previous capture.
    pub elapsed_ns: u64,
    /// Physical counters in register bank order.
    pub raw: [Counts; N],
    /// Interval counts of the busiest channel per group.
    pub groups: [Channel; G],
}
