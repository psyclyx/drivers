//! Counter layout, events and statistics.
//! linux: drivers/perf/arm_smmu_pmu.c.
use crate::{Result, Unsupported};

/// Counters the driver handles. The set and clear registers it uses have
/// one word.
pub const MAX: usize = 32;
/// First value of a counter: half of the smallest range, so an overflow is
/// noticed long before the count is ambiguous. linux: SMMU_COUNTER_RELOAD.
pub const START: u64 = 1 << 31;

/// Events of the architecture that Linux names. Others implemented by the
/// SMMU work by number.
pub mod event {
    /// Cycles.
    pub const CYCLES: u16 = 0x0;
    /// Every 64th cycle.
    pub const CYCLES_64: u16 = 0x1;
    /// TLB entries allocated.
    pub const TLB_ALLOCATE: u16 = 0x8;
    /// TLB entries allocated for reads.
    pub const TLB_READ: u16 = 0x9;
    /// TLB entries allocated for writes.
    pub const TLB_WRITE: u16 = 0xa;
    /// Transactions.
    pub const ACCESS: u16 = 0x10;
    /// Read transactions.
    pub const READ_ACCESS: u16 = 0x11;
    /// Write transactions.
    pub const WRITE_ACCESS: u16 = 0x12;
}

/// Number and size of the counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// The configuration register.
    pub raw: u32,
    /// Counters in all.
    pub counters: u8,
    /// Counter groups, one per translation buffer unit.
    pub groups: u8,
    /// Highest bit of a counter.
    pub top: u8,
}
impl Layout {
    /// Decode the configuration register. linux: get_num_counters,
    /// get_num_countergroups, smmu_pmu_probe.
    pub const fn parse(raw: u32) -> Result<Self> {
        let counters = (raw & 0xff) + 1;
        let groups = (raw >> 24) + 1;
        let top = raw >> 8 & 0x3f;
        if counters > MAX as u32 || groups > counters || top < 31 {
            return Err(crate::Error::Unsupported(Unsupported::Layout(raw)));
        }
        Ok(Self {
            raw,
            counters: counters as u8,
            groups: groups as u8,
            top: top as u8,
        })
    }
    /// Counters per group. A remainder stays unused, like in Linux.
    pub const fn per_group(self) -> u8 {
        self.counters / self.groups
    }
    /// Whether counters are read as 32-bit registers, four bytes apart.
    pub const fn narrow(self) -> bool {
        self.top == 31
    }
    /// Bits of a counter.
    pub const fn mask(self) -> u64 {
        u64::MAX >> (63 - self.top)
    }
    /// One bit per counter.
    pub const fn present(self) -> u32 {
        u32::MAX >> (32 - self.counters)
    }
    /// What was counted between two readings no more than one wrap apart.
    /// linux: smmu_pmu_event_update.
    pub const fn delta(self, previous: u64, now: u64) -> u64 {
        now.wrapping_sub(previous) & self.mask()
    }
}

/// Statistics of the translation control unit. The number is the Linux
/// event number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Stat {
    /// Lookups in the main TLB.
    MainLookup = 0x88,
    /// Lookups in the first walk cache.
    Walk1Lookup = 0x90,
    /// Lookups in the second walk cache.
    Walk2Lookup = 0x94,
    /// Lookups in intermediate cache 0.
    Inner0Lookup = 0x98,
    /// Lookups in intermediate cache 1.
    Inner1Lookup = 0x9c,
    /// Lookups in intermediate cache 2.
    Inner2Lookup = 0xa0,
    /// Lookups in intermediate cache 3.
    Inner3Lookup = 0xa4,
    /// Lookups in intermediate cache 4.
    Inner4Lookup = 0xa8,
    /// Hits in the main TLB.
    MainHit = 0xac,
    /// Hits in the prefetch buffer.
    PrefetchHit = 0xb0,
    /// Hits in the first walk cache.
    Walk1Hit = 0xb4,
    /// Hits in the second walk cache.
    Walk2Hit = 0xb8,
    /// Hits in intermediate cache 0.
    Inner0Hit = 0xbc,
    /// Hits in intermediate cache 1.
    Inner1Hit = 0xc0,
    /// Hits in intermediate cache 2.
    Inner2Hit = 0xc4,
    /// Hits in intermediate cache 3.
    Inner3Hit = 0xc8,
    /// Hits in intermediate cache 4.
    Inner4Hit = 0xcc,
    /// Page table walks.
    Walks = 0xd0,
    /// Walk queue filled up to a half. linux: PTWQ_2BY4_1BY4.
    QueueLow = 0xd4,
    /// Walk queue filled beyond that. linux: PTWQ_4BY4_3BY4.
    QueueHigh = 0xd8,
}
impl Stat {
    /// All of them in register order.
    pub const ALL: [Self; 20] = [
        Self::MainLookup,
        Self::Walk1Lookup,
        Self::Walk2Lookup,
        Self::Inner0Lookup,
        Self::Inner1Lookup,
        Self::Inner2Lookup,
        Self::Inner3Lookup,
        Self::Inner4Lookup,
        Self::MainHit,
        Self::PrefetchHit,
        Self::Walk1Hit,
        Self::Walk2Hit,
        Self::Inner0Hit,
        Self::Inner1Hit,
        Self::Inner2Hit,
        Self::Inner3Hit,
        Self::Inner4Hit,
        Self::Walks,
        Self::QueueLow,
        Self::QueueHigh,
    ];
    /// Register number in the array.
    pub const fn index(self) -> usize {
        (self as usize - 0x88) / 4
    }
}
