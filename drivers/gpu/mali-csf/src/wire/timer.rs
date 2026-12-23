//! Durations as the firmware's timer fields count them.
//!
//! A timer field counts units of 1024 ticks, unless the `NO_MODIFIER` bit in
//! the matching configuration word makes it count single ticks. This driver
//! always clears that bit, so [`units`] is the only conversion there is and
//! the two conventions cannot be mixed.
//!
//! linux: `panthor_fw_conv_timeout()`. kbase sets `NO_MODIFIER` instead.

use core::time::Duration;

/// Largest count a field holds. linux: `GLB_TIMER_VAL`
pub const MAX: u32 = 0x7fff_ffff;
const FROM_CYCLES: u32 = 1 << 31;

/// What drives the firmware's timers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// The system timestamp (the Arm generic timer), at this many Hz.
    Timestamp(u32),
    /// The GPU's cycle counter, at this many Hz. Its rate follows DVFS.
    Cycles(u32),
}

/// The timer field for `d`, rounded up. Never 0, which would mean "off", and
/// for the core power-off timer would hand the shader cores to the host.
#[must_use]
pub const fn units(d: Duration, source: Source) -> u32 {
    let (hz, flag) = match source {
        Source::Timestamp(hz) => (hz, 0),
        Source::Cycles(hz) => (hz, FROM_CYCLES),
    };
    let count = (d.as_nanos().saturating_mul(hz as u128)).div_ceil(1_000_000_000 << 10);
    let count = if count == 0 {
        1
    } else if count > MAX as u128 {
        MAX
    } else {
        count as u32
    };
    count | flag
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounds_up_saturates_and_is_never_zero() {
        let ts = Source::Timestamp(24_576_000);
        assert_eq!(units(Duration::from_millis(10), ts), 240);
        assert_eq!(units(Duration::from_nanos(1), ts), 1);
        assert_eq!(units(Duration::ZERO, ts), 1);
        assert_eq!(units(Duration::MAX, ts), MAX);
        assert_eq!(
            units(Duration::from_millis(1), Source::Cycles(0)),
            1 << 31 | 1
        );
    }
}
