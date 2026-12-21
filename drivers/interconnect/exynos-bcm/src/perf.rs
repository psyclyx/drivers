//! PPMU scheduling and counter selection.
//! linux: exynos-bcm_dbg-ppmu.c, platform_pmu_get_event_idx,
//! platform_pmu_event_control and platform_pmu_event_sample_control.
use crate::{Events, Filter, Invalid, Result, Sample};
/// PPMU event code with an optional peak bit, or the cycle pseudo-event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event(u16);
impl Event {
    /// Decode the nine-bit perf configuration. Counter code 255 is
    /// reserved for cycles and cannot request peak mode.
    #[must_use]
    pub const fn from_raw(code: u16) -> Option<Self> {
        if code < 0x1ff { Some(Self(code)) } else { None }
    }
    /// Linux perf configuration.
    #[must_use]
    pub const fn raw(self) -> u16 {
        self.0
    }
    /// Multi-bit inputs need one of the four wide slots.
    #[must_use]
    pub const fn wide(self) -> bool {
        self.0 >= 0x20 && self.0 != Self::CYCLES.0
    }
    /// Peak sampling.
    #[must_use]
    pub const fn peak(self) -> bool {
        self.0 & 0x100 != 0
    }
    /// PPMU event `rd-actv`.
    pub const RD_ACTV: Self = Self(0x0);
    /// PPMU event `wr-actv`.
    pub const WR_ACTV: Self = Self(0x1);
    /// PPMU event `rd-req`.
    pub const RD_REQ: Self = Self(0x2);
    /// PPMU event `wr-req`.
    pub const WR_REQ: Self = Self(0x3);
    /// PPMU event `rd-data`.
    pub const RD_DATA: Self = Self(0x4);
    /// PPMU event `wr-data`.
    pub const WR_DATA: Self = Self(0x5);
    /// PPMU event `wr-resp`.
    pub const WR_RESP: Self = Self(0x6);
    /// PPMU event `rd-last`.
    pub const RD_LAST: Self = Self(0x7);
    /// PPMU event `wr-last`.
    pub const WR_LAST: Self = Self(0x8);
    /// PPMU event `rd-req-blk`.
    pub const RD_REQ_BLK: Self = Self(0x10);
    /// PPMU event `wr-req-blk`.
    pub const WR_REQ_BLK: Self = Self(0x11);
    /// PPMU event `rd-data-blk`.
    pub const RD_DATA_BLK: Self = Self(0x12);
    /// PPMU event `wr-data-blk`.
    pub const WR_DATA_BLK: Self = Self(0x13);
    /// PPMU event `wr-resp-blk`.
    pub const WR_RESP_BLK: Self = Self(0x14);
    /// PPMU event `rd-req-fix`.
    pub const RD_REQ_FIX: Self = Self(0x15);
    /// PPMU event `wr-req-fix`.
    pub const WR_REQ_FIX: Self = Self(0x16);
    /// PPMU event `any-req-fix`.
    pub const ANY_REQ_FIX: Self = Self(0x17);
    /// PPMU event `rd-req-wrap2`.
    pub const RD_REQ_WRAP2: Self = Self(0x18);
    /// PPMU event `wr-req-wrap2`.
    pub const WR_REQ_WRAP2: Self = Self(0x19);
    /// PPMU event `any-req-wrap2`.
    pub const ANY_REQ_WRAP2: Self = Self(0x1a);
    /// PPMU event `rd-req-bst`.
    pub const RD_REQ_BST: Self = Self(0x1b);
    /// PPMU event `wr-req-bst`.
    pub const WR_REQ_BST: Self = Self(0x1c);
    /// PPMU event `any-req-bst`.
    pub const ANY_REQ_BST: Self = Self(0x1d);
    /// PPMU event `rd-smpl`.
    pub const RD_SMPL: Self = Self(0x1e);
    /// PPMU event `wr-smpl`.
    pub const WR_SMPL: Self = Self(0x1f);
    /// PPMU event `sum-rw-actv`.
    pub const SUM_RW_ACTV: Self = Self(0x20);
    /// PPMU event `sum-rw-req`.
    pub const SUM_RW_REQ: Self = Self(0x21);
    /// PPMU event `sum-rw-data`.
    pub const SUM_RW_DATA: Self = Self(0x22);
    /// PPMU event `sum-rw-req-blk`.
    pub const SUM_RW_REQ_BLK: Self = Self(0x23);
    /// PPMU event `sum-rd-lat`.
    pub const SUM_RD_LAT: Self = Self(0x24);
    /// PPMU event `sum-wr-lat`.
    pub const SUM_WR_LAT: Self = Self(0x25);
    /// PPMU event `rd-smpl-lat`.
    pub const RD_SMPL_LAT: Self = Self(0x26);
    /// PPMU event `wr-smpl-lat`.
    pub const WR_SMPL_LAT: Self = Self(0x27);
    /// PPMU event `rd-stl`.
    pub const RD_STL: Self = Self(0x28);
    /// PPMU event `wr-stl`.
    pub const WR_STL: Self = Self(0x29);
    /// PPMU event `rd-req-vc0`.
    pub const RD_REQ_VC0: Self = Self(0x30);
    /// PPMU event `rd-req-vc1`.
    pub const RD_REQ_VC1: Self = Self(0x31);
    /// PPMU event `rd-req-vc2`.
    pub const RD_REQ_VC2: Self = Self(0x32);
    /// PPMU event `rd-req-vc3`.
    pub const RD_REQ_VC3: Self = Self(0x33);
    /// PPMU event `wr-req-vc0`.
    pub const WR_REQ_VC0: Self = Self(0x38);
    /// PPMU event `wr-req-vc1`.
    pub const WR_REQ_VC1: Self = Self(0x39);
    /// PPMU event `wr-req-vc2`.
    pub const WR_REQ_VC2: Self = Self(0x3a);
    /// PPMU event `wr-req-vc3`.
    pub const WR_REQ_VC3: Self = Self(0x3b);
    /// PPMU event `sum-rd-lat-vc0`.
    pub const SUM_RD_LAT_VC0: Self = Self(0x40);
    /// PPMU event `sum-rd-lat-vc1`.
    pub const SUM_RD_LAT_VC1: Self = Self(0x41);
    /// PPMU event `sum-rd-lat-vc2`.
    pub const SUM_RD_LAT_VC2: Self = Self(0x42);
    /// PPMU event `sum-rd-lat-vc3`.
    pub const SUM_RD_LAT_VC3: Self = Self(0x43);
    /// PPMU event `sum-wr-lat-vc0`.
    pub const SUM_WR_LAT_VC0: Self = Self(0x48);
    /// PPMU event `sum-wr-lat-vc1`.
    pub const SUM_WR_LAT_VC1: Self = Self(0x49);
    /// PPMU event `sum-wr-lat-vc2`.
    pub const SUM_WR_LAT_VC2: Self = Self(0x4a);
    /// PPMU event `sum-wr-lat-vc3`.
    pub const SUM_WR_LAT_VC3: Self = Self(0x4b);
    /// PPMU event `max-rw-actv`.
    pub const MAX_RW_ACTV: Self = Self(0x120);
    /// PPMU event `max-rw-req`.
    pub const MAX_RW_REQ: Self = Self(0x121);
    /// PPMU event `max-rw-data`.
    pub const MAX_RW_DATA: Self = Self(0x122);
    /// PPMU event `max-rw-req-blk`.
    pub const MAX_RW_REQ_BLK: Self = Self(0x123);
    /// PPMU event `max-rd-lat`.
    pub const MAX_RD_LAT: Self = Self(0x124);
    /// PPMU event `max-wr-lat`.
    pub const MAX_WR_LAT: Self = Self(0x125);
    /// PPMU event `rd-max-smpl-lat`.
    pub const RD_MAX_SMPL_LAT: Self = Self(0x126);
    /// PPMU event `wr-max-smpl-lat`.
    pub const WR_MAX_SMPL_LAT: Self = Self(0x127);
    /// PPMU event `cycles`.
    pub const CYCLES: Self = Self(0xff);
}
/// Selected PPMU counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter(u8);
impl Counter {
    /// Separate cycle counter.
    pub const CYCLES: Self = Self(31);
    /// Decode a hardware or perf counter index.
    #[must_use]
    pub const fn from_index(index: u8) -> Option<Self> {
        if index < 8 || index == 31 {
            Some(Self(index))
        } else {
            None
        }
    }
    /// Linux counter index.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.0
    }
    /// Select a cumulative or interval measurement.
    #[inline]
    #[must_use]
    pub const fn read(self, row: &Sample) -> u64 {
        if self.0 == 31 {
            row.cycles
        } else {
            row.counts[self.0 as usize]
        }
    }
    /// Difference between successive 64-bit accumulator snapshots,
    /// including a wrap. Take a new baseline after reprogramming.
    #[inline]
    #[must_use]
    pub const fn delta(self, previous: &Sample, current: &Sample) -> u64 {
        self.read(current).wrapping_sub(self.read(previous))
    }
}
/// Per-monitor bank. Keep it with the caller's performance context.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Group {
    selectors: Events,
    peaks: u8,
    cycles: bool,
}
pub(crate) const fn slot(used: u8, wide: bool) -> Option<u8> {
    // Narrow inputs prefer slots 0,1,4,5. Preserve scarce multi-bit
    // inputs for event classes that cannot use a narrow slot.
    let narrow = !used & 0x33;
    let available = if wide || narrow == 0 {
        !used & 0xcc
    } else {
        narrow
    };
    if available == 0 {
        None
    } else {
        Some(available.trailing_zeros() as u8)
    }
}
impl Group {
    /// Empty hardware configuration.
    pub const EMPTY: Self = Self {
        selectors: Events::DISABLED,
        peaks: 0,
        cycles: false,
    };
    /// Bitmap of programmable counters in use.
    #[must_use]
    pub fn used(&self) -> u8 {
        self.selectors
            .codes
            .iter()
            .enumerate()
            .fold(0, |mask, (i, &code)| mask | (u8::from(code != 0xff) << i))
    }
    /// Allocate a compatible slot or the cycle counter.
    pub fn add(&mut self, event: Event) -> Result<Counter> {
        if event == Event::CYCLES {
            if self.cycles {
                return Err(Invalid::Full.into());
            }
            self.cycles = true;
            return Ok(Counter::CYCLES);
        }
        let index = slot(self.used(), event.wide()).ok_or(Invalid::Full)?;
        self.selectors.codes[usize::from(index)] = event.raw() as u8;
        self.peaks |= u8::from(event.peak()) << index;
        Ok(Counter(index))
    }
    /// Allocate a complete event group atomically, preserving the current
    /// assignments if any event cannot be scheduled.
    pub fn extend<const N: usize>(&mut self, events: [Event; N]) -> Result<[Counter; N]> {
        let mut next = *self;
        let mut counters = [Counter::CYCLES; N];
        for (out, event) in counters.iter_mut().zip(events) {
            *out = next.add(event)?;
        }
        *self = next;
        Ok(counters)
    }
    /// Free an occupied index. Discard the corresponding baseline.
    pub fn remove(&mut self, counter: Counter) -> Result<()> {
        let i = counter.index();
        if counter == Counter::CYCLES && self.cycles {
            self.cycles = false;
        } else if i < 8 && self.selectors.codes[usize::from(i)] != 0xff {
            self.selectors.codes[usize::from(i)] = 0xff;
            self.peaks &= !(1 << i);
        } else {
            return Err(Invalid::Counter.into());
        }
        Ok(())
    }
    /// Firmware event and peak selection messages.
    #[must_use]
    pub const fn settings(&self) -> (Events, Filter) {
        (
            self.selectors,
            Filter {
                active: self.peaks,
                ..Filter::NONE
            },
        )
    }
    /// At least one active event.
    #[must_use]
    pub fn active(&self) -> bool {
        self.cycles || self.used() != 0
    }
}
