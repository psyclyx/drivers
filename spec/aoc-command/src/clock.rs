//! AoC clock correlation. linux: aoc.c clock_offset,
//! sys_tick_to_aoc_tick and aoc_clock_and_kernel_boottime_show.
//! The offset is a raw little-endian u64, in *system* counter ticks.
use core::num::NonZeroU32;

/// One clock relation within the lifetime of an AoC firmware generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    offset: u64,
    divider: NonZeroU32,
}
impl Clock {
    /// Use the firmware directory's system_clock_offset bits and the
    /// platform's divider. An absent clock cannot produce timestamps.
    pub const fn new(raw_offset: u64, divider: u32) -> Option<Self> {
        match NonZeroU32::new(divider) {
            Some(divider) => Some(Self {
                offset: raw_offset,
                divider,
            }),
            None => None,
        }
    }
    /// Offset as two's-complement AP ticks relative to AoC.
    pub const fn signed_offset(self) -> i64 {
        self.offset.cast_signed()
    }
    /// Unchanged offset bits from the directory.
    pub const fn raw_offset(self) -> u64 {
        self.offset
    }
    /// AP counter ticks per AoC tick.
    pub const fn divider(self) -> u32 {
        self.divider.get()
    }
    /// Exact Linux u64 operation. Subtract before division and preserve
    /// modulo-2^64 counter wrap. Use [`Self::checked`] to reject a sample
    /// that would cross a counter epoch.
    pub const fn wrapping(self, system: u64) -> u64 {
        system.wrapping_sub(self.offset) / self.divider() as u64
    }
    /// Apply the signed offset without wrapping. Reject a negative
    /// elapsed count or overflow *before* division.
    pub const fn checked(self, system: u64) -> Option<u64> {
        let delta = system.checked_sub_signed(self.signed_offset());
        match delta {
            Some(count) => Some(count / self.divider() as u64),
            None => None,
        }
    }
    /// Convert an AoC tick boundary back to its first AP tick in the
    /// same linear epoch. A partial first bucket may begin before zero.
    pub const fn boundary(self, ticks: u64) -> Option<u64> {
        match ticks.checked_mul(self.divider() as u64) {
            Some(delta) => delta.checked_add_signed(self.signed_offset()),
            None => None,
        }
    }
    /// Correlate two host readings sampled together. Use host boottime
    /// (including suspend) for the second argument.
    pub const fn correlate(self, system: u64, host_ns: u64) -> Option<Stamp> {
        match self.checked(system) {
            Some(ticks) => Some(Stamp { ticks, host_ns }),
            None => None,
        }
    }
}
/// One AoC tick reading and a simultaneous host clock reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stamp {
    /// AoC counter in ticks.
    pub ticks: u64,
    /// Host boottime in nanoseconds.
    pub host_ns: u64,
}
fn nanoseconds(ticks: u64, hz: u32) -> Option<i128> {
    (i128::from(ticks) * 1_000_000_000).checked_div(i128::from(hz))
}
impl Stamp {
    /// Signed host-minus-hub offset for a hub epoch starting at tick
    /// zero. Use the actual hub counter frequency in Hz. Truncate the
    /// hub reading to integer nanoseconds before subtraction. Returns
    /// `None` for a stopped clock or an offset outside signed 64 bits.
    pub fn host_offset(self, hz: u32) -> Option<i64> {
        i64::try_from(i128::from(self.host_ns) - nanoseconds(self.ticks, hz)?).ok()
    }
    /// Translate a nearby AoC tick reading to boottime using the actual
    /// AoC counter frequency. Scale the delta to avoid overflowing an
    /// absolute time conversion. Round sub-nanosecond deltas toward zero.
    pub fn to_host(self, ticks: u64, hz: u32) -> Option<u64> {
        let ns = u64::try_from(nanoseconds(ticks.abs_diff(self.ticks), hz)?).ok()?;
        if ticks >= self.ticks {
            self.host_ns.checked_add(ns)
        } else {
            self.host_ns.checked_sub(ns)
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn offset() {
    let system: u64 = kani::any();
    let offset: i64 = kani::any();
    let c = Clock::new(offset.cast_unsigned(), 1).unwrap();
    let exact = i128::from(system) - i128::from(offset);
    if let Some(t) = c.checked(system) {
        assert_eq!(i128::from(t), exact);
        assert_eq!(t, c.wrapping(system));
        assert_eq!(c.boundary(t), Some(system));
    } else {
        assert!(exact < 0 || exact > i128::from(u64::MAX));
    }
}
#[cfg(kani)]
#[kani::proof]
fn rounding() {
    let t: u64 = kani::any();
    let c = Clock::new(kani::any(), 4).unwrap();
    if let Some(value) = c.checked(t) {
        assert_eq!(value, c.wrapping(t));
        if let Some(base) = c.boundary(value) {
            assert!(base <= t && t - base < 4);
        }
    }
}
