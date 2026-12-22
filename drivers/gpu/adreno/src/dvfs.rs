//! Choosing an operating point. The numbers are in the chip's row; the
//! clocks, the rail and the bus votes are the caller's.
//!
//! The caller changes a level in this order: bus vote, then rail and clock,
//! the rail first when rising and last when falling
//! (`kgsl_pwrctrl_pwrlevel_change()`). No GPU register is involved. The
//! PLL behind the core clock runs at twice [`Level::hz`].
use crate::chip::Level;
use core::time::Duration;

/// Ticks per second of the counters below.
pub const XO_HZ: u64 = 19_200_000;

/// Both counters at one moment ([`Controller::sample`]).
///
/// [`Controller::sample`]: crate::Controller::sample
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Sample {
    /// Ticks during which any block was busy.
    pub busy: u64,
    /// Ticks.
    pub total: u64,
}

impl Sample {
    /// Busy time since `earlier`, in thousandths. `None` if no time has
    /// passed or a counter restarted in between, as it does with every
    /// power cycle.
    #[must_use]
    pub fn load_since(self, earlier: Self) -> Option<u16> {
        let total = self.total.checked_sub(earlier.total).filter(|&t| t > 0)?;
        let busy = self.busy.checked_sub(earlier.busy)?;
        Some((u128::from(busy.min(total)) * 1000 / u128::from(total)) as u16)
    }

    /// The timestamp as time.
    #[must_use]
    pub const fn time(self) -> Duration {
        let secs = self.total / XO_HZ;
        let nanos = self.total % XO_HZ * 1_000_000_000 / XO_HZ;
        Duration::new(secs, nanos as u32)
    }
}

/// The slowest of `levels` (fastest first) that would have been busy for at
/// most `target` thousandths with the load seen at `current`. The fastest
/// if none would. `None` if `current` is not an index.
#[must_use]
pub fn choose(levels: &[Level], current: usize, load: u16, target: u16) -> Option<usize> {
    let work = u64::from(levels.get(current)?.hz) * u64::from(load);
    let fits = |l: &Level| u64::from(l.hz) * u64::from(target) >= work;
    Some(levels.iter().rposition(fits).unwrap_or(0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Chip, ChipId, Variant};
    use proptest::prelude::*;

    #[test]
    fn a_restarted_counter_is_no_load() {
        let s = |busy, total| Sample { busy, total };
        assert_eq!(s(50, 100).load_since(s(0, 0)), Some(500));
        assert_eq!(s(200, 100).load_since(s(0, 0)), Some(1000));
        assert_eq!(s(0, 5).load_since(s(0, 100)), None);
        assert_eq!(s(0, 200).load_since(s(9, 100)), None);
        assert_eq!(s(1, 1).load_since(s(1, 1)), None);
        assert_eq!(s(0, XO_HZ * 3 / 2).time(), Duration::from_millis(1500));
    }

    proptest! {
        #[test]
        fn chosen_level_is_the_slowest_that_fits(
            current in 0usize..7, load in 0u16..=1000, target in 1u16..=1000,
        ) {
            let levels = Chip::find(ChipId(0x0601_0900), Variant::Wrapper).unwrap().levels;
            let work = u64::from(levels[current].hz) * u64::from(load);
            let fits = |i: usize| u64::from(levels[i].hz) * u64::from(target) >= work;
            let i = choose(levels, current, load, target).unwrap();
            prop_assert!(fits(i) || i == 0);
            prop_assert!(i + 1 == levels.len() || !fits(i + 1));
            prop_assert_eq!(choose(levels, 7, load, target), None);
        }
    }
}
