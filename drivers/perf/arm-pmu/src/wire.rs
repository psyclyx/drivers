//! Counter selection, width handling and event filters. Linux
//! drivers/perf/arm_pmuv3.c and drivers/perf/arm_dsu_pmu.c.
use crate::{
    Invalid, Result, Unsupported,
    regs::{CHAIN, CPU_CYCLES, CYCLE, EXCLUDE_EL0, EXCLUDE_EL1, INCLUDE_EL2},
};
/// System register bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// Per-CPU PMUv3.
    Core,
    /// Shared DynamIQ counters.
    Dsu,
}

/// Requested event width.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Width {
    /// Widest value in one hardware counter.
    Native,
    /// Logical 32-bit overflow including on long counters.
    Short,
    /// Full 64-bit events, using paired counters when needed.
    Long,
}

/// Execution levels counted by an event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    /// Include EL0.
    pub user: bool,
    /// Include EL1.
    pub kernel: bool,
    /// Include EL2.
    pub hypervisor: bool,
}

impl Filter {
    /// All normal execution levels.
    pub const ALL: Self = Self {
        user: true,
        kernel: true,
        hypervisor: true,
    };
    /// PMEVTYPER and PMCCFILTR privilege controls.
    #[must_use]
    pub const fn bits(self) -> u64 {
        ((!self.user as u64) * EXCLUDE_EL0)
            | ((!self.kernel as u64) * EXCLUDE_EL1)
            | ((self.hypervisor as u64) * INCLUDE_EL2)
    }
}
/// A pinned raw event. Common event codes are in [crate::regs].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Event selector.
    pub code: u16,
    /// Requested overflow width.
    pub width: Width,
    /// Execution levels.
    pub filter: Filter,
    /// Sampling interval, absent for counting.
    pub period: Option<core::num::NonZeroU64>,
    /// Number of events per cycle for thresholding.
    pub threshold: u16,
    /// Three-bit threshold comparison and count mode.
    pub control: u8,
}

impl Event {
    /// Count a hardware selector at native width without filtering.
    #[must_use]
    pub const fn raw(code: u16) -> Self {
        Self {
            code,
            width: Width::Native,
            filter: Filter::ALL,
            period: None,
            threshold: 0,
            control: 0,
        }
    }
    /// Program the event type. The cycle counter has a dedicated filter.
    #[inline]
    #[must_use]
    pub const fn selector(self, unit: Unit) -> u64 {
        let code = self.code as u64;
        match unit {
            Unit::Dsu => code,
            Unit::Core => {
                code | self.filter.bits()
                    | ((self.threshold as u64) << 32)
                    | ((self.control as u64) << 61)
            }
        }
    }
}
/// Immutable capabilities sampled before starting the bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Bank kind.
    pub unit: Unit,
    /// PMUVer for the CPU bank, zero for DSU.
    pub version: u8,
    /// Number of general counters.
    pub counters: u8,
    /// Cycle counter implemented.
    pub cycle: bool,
    /// General counters implement native 64-bit counting.
    pub long: bool,
    /// Common event bitmap, selectors 0 through 63.
    pub common: u64,
    /// Extended common bitmap, selectors 0x4000 through 0x403f.
    pub extended: u64,
    /// PMMIR_EL1 for PMUv3p4 and above.
    pub pmmir: u32,
    /// Enabled group zero activity counters.
    pub activity: u8,
    /// PMCR implementer.
    pub implementer: u8,
    /// PMCR bank identifier.
    pub id: u8,
}

impl Detected {
    /// Mask of programmable counters plus the cycle counter.
    #[must_use]
    pub const fn mask(self) -> u32 {
        let count = if self.counters > 31 {
            31
        } else {
            self.counters
        };
        ((1 << count) - 1) | ((self.cycle as u32) << CYCLE)
    }
    /// Advertised architectural event support. Other raw events are
    /// implementation-defined and can still be requested by the caller.
    #[must_use]
    pub const fn advertised(self, code: u16) -> Option<bool> {
        match code {
            0..=63 => Some(self.common & (1 << code) != 0),
            0x4000..=0x403f if matches!(self.unit, Unit::Core) => {
                Some(self.extended & (1 << (code - 0x4000)) != 0)
            }
            _ => None,
        }
    }
    /// Event threshold capacity, bounded by the event type field.
    #[must_use]
    pub const fn max_threshold(self) -> u16 {
        let bits = (self.pmmir >> 20) & 15;
        if bits >= 12 { 4095 } else { (1 << bits) - 1 }
    }
    /// Select a free counter. CPU cycle events prefer PMCCNTR. When
    /// 64-bit general events are unavailable, reserve an even/odd pair
    /// atomically and attach the interrupt to the high counter.
    #[inline]
    pub fn allocate(self, used: u32, event: Event, avoid_cycle: bool) -> Result<Layout> {
        if event.code == CHAIN {
            return Err(Invalid::Reserved.into());
        }
        if event.control > 7
            || event.threshold > self.max_threshold()
            || event.threshold == 0 && event.control != 0
        {
            return Err(Invalid::Threshold.into());
        }
        if self.unit == Unit::Dsu
            && (event.filter != Filter::ALL || event.period.is_some() || event.threshold != 0)
        {
            return Err(Unsupported::Event.into());
        }
        let free = self.mask() & !used;
        let cycle = event.code == CPU_CYCLES
            && event.threshold == 0
            && !avoid_cycle
            && free & (1 << CYCLE) != 0;
        let native_long = self.long || cycle;
        let pair = event.width == Width::Long && !native_long;
        let general = free & !(1 << CYCLE);
        let primary = if cycle {
            CYCLE
        } else if pair {
            if self.unit == Unit::Dsu {
                return Err(Unsupported::Event.into());
            }
            let candidates = general & (general << 1) & 0xaaaa_aaaa;
            if candidates == 0 {
                return Err(Invalid::Full.into());
            }
            candidates.trailing_zeros() as u8
        } else {
            if general == 0 {
                return Err(Invalid::Full.into());
            }
            general.trailing_zeros() as u8
        };
        let short = !pair && (!native_long || event.width == Width::Short);
        let layout = Layout {
            primary,
            pair,
            short,
            bias: short && native_long,
        };
        if event.period.is_some_and(|n| n.get() > layout.mask() >> 1) {
            return Err(Invalid::Period.into());
        }
        Ok(layout)
    }
}
/// A checked counter assignment. Index zero is a general counter.
/// For a pair, `primary` is the odd, high-half counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    primary: u8,
    pair: bool,
    short: bool,
    bias: bool,
}
impl Layout {
    /// Completion bit and interrupt index.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.primary
    }
    /// Low counter of a pair, otherwise the single allocated index.
    #[must_use]
    pub const fn low(self) -> u8 {
        self.primary - self.pair as u8
    }
    /// Chained using adjacent event registers.
    #[must_use]
    pub const fn paired(self) -> bool {
        self.pair
    }
    /// Counter enable and ownership mask.
    #[must_use]
    pub const fn bits(self) -> u32 {
        (1 << self.primary) | (1 << self.low())
    }
    /// Logical count width.
    #[must_use]
    pub const fn mask(self) -> u64 {
        if self.short {
            u32::MAX as u64
        } else {
            u64::MAX
        }
    }
    /// Convert a logical count into a hardware write. Set the upper
    /// half on a long counter used for short events to retain a 32-bit IRQ.
    #[inline]
    #[must_use]
    pub const fn encode(self, count: u64) -> u64 {
        let low = count & self.mask();
        if self.bias {
            low | 0xffff_ffff_0000_0000
        } else {
            low
        }
    }
    /// Distance from a previous hardware count, allowing rollover.
    #[inline]
    #[must_use]
    pub const fn delta(self, current: u64, previous: u64) -> u64 {
        current.wrapping_sub(previous) & self.mask()
    }
    /// Nominal reload interval. Half range leaves latency headroom
    /// on free-running counters without an explicit sample period.
    #[must_use]
    pub fn period(self, event: Event) -> u64 {
        event
            .period
            .map_or(self.mask() >> 1, core::num::NonZeroU64::get)
    }
}
/// Extract PMCEID0 and PMCEID1 halves in increasing selector order.
#[must_use]
pub const fn event_bitmap(words: [u64; 2], extended: bool) -> u64 {
    let shift = if extended { 32 } else { 0 };
    (words[0] >> shift) & 0xffff_ffff | ((words[1] >> shift) << 32)
}
