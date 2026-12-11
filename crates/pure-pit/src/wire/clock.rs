//! Counter arithmetic: `PIT_LATCH`, ticks ↔ nanoseconds, the clockevent
//! bounds, and the free-running-counter rule of `i8253_read()`.

use crate::error::Invalid;
use crate::regs::PIT_TICK_RATE;

/// Smallest one-shot delta Linux registers (`clockevents_config_and_register(.., 0xF, ..)`).
pub const MIN_DELTA: u16 = 0xf;
/// Largest one-shot delta Linux registers (`.., 0x7FFF)`).
pub const MAX_DELTA: u16 = 0x7fff;
/// Nanoseconds per second.
pub const NSEC_PER_SEC: u64 = 1_000_000_000;

/// The lowest rate whose `PIT_LATCH` fits 16 bits (18 Hz gives 66288).
pub const MIN_HZ: u32 = 19;
/// The highest rate whose `PIT_LATCH` is not zero (`2 * PIT_TICK_RATE`
/// rounds to a latch of 1; one more rounds to 0).
pub const MAX_HZ: u32 = 2 * PIT_TICK_RATE;

/// `PIT_LATCH` for a tick rate: `(PIT_TICK_RATE + HZ/2) / HZ`, rounded to
/// the nearest count. Rejects rates whose latch does not fit 16 bits
/// (below [`MIN_HZ`]) or rounds to zero (above [`MAX_HZ`]). The domain
/// check comes first, so the division only ever sees `MIN_HZ..=MAX_HZ`
/// (which the unit tests cover exhaustively).
#[inline]
pub const fn latch_for_hz(hz: u32) -> Result<u16, Invalid> {
    if hz < MIN_HZ || hz > MAX_HZ {
        return Err(Invalid::Frequency(hz));
    }
    Ok(((PIT_TICK_RATE + hz / 2) / hz) as u16)
}

/// Counter ticks to nanoseconds at `PIT_TICK_RATE`, rounded down.
#[inline]
#[must_use]
pub const fn ticks_to_ns(ticks: u64) -> u64 {
    ((ticks as u128 * NSEC_PER_SEC as u128) / PIT_TICK_RATE as u128) as u64
}

/// Nanoseconds to counter ticks at `PIT_TICK_RATE`, rounded down.
#[inline]
#[must_use]
pub const fn ns_to_ticks(ns: u64) -> u64 {
    ((ns as u128 * PIT_TICK_RATE as u128) / NSEC_PER_SEC as u128) as u64
}

/// The state `i8253_read()` keeps between reads (`old_count`, `old_jifs`).
///
/// "Since the PIT overflows every tick, its not very useful to just read
/// by itself. So use jiffies to emulate a free running counter": the
/// caller latches the count, reads its jiffies, and this turns the two
/// into a monotone value in `jiffies * latch + ticks`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ClocksourceState {
    old_count: u16,
    old_jifs: u32,
}

/// What one `i8253_read()` produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClocksourceRead {
    /// `jifs * latch + (latch - 1 - count)` (one below `jifs * latch` when
    /// `count == latch` in a jiffy with no prior read, as in Linux).
    pub value: u64,
    /// The count read above `latch` ("VIA686a test code"): the caller
    /// must reprogram the periodic latch (`pit_set_periodic`).
    pub relatch: bool,
}

impl ClocksourceState {
    /// Fresh state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            old_count: 0,
            old_jifs: 0,
        }
    }

    /// `i8253_read()` after the latch: `count` is the latched channel 0
    /// count, `jifs` the jiffies read *before* latching ("it cannot be
    /// newer"), `latch` the periodic reload value.
    #[inline]
    pub fn read(&mut self, count: u16, jifs: u32, latch: u16) -> ClocksourceRead {
        let (count, relatch) = self.rule(count, jifs, latch);
        // `count = (PIT_LATCH - 1) - count` in a signed int: a count of
        // exactly `latch` (mode 2's first tick after reload) is -1, one
        // below the jiffy's base. Saturates at 0 for jiffy 0 (and never
        // underflows, even for a nonsensical latch of 0).
        let top = u64::from(jifs) * u64::from(latch) + u64::from(latch);
        ClocksourceRead {
            value: top.saturating_sub(u64::from(count) + 1),
            relatch,
        }
    }

    /// The two corrections of `i8253_read()` on the latched count, without
    /// the arithmetic: returns the count to use and whether to relatch.
    /// Split out so the rule is provable without symbolic multiplication.
    #[inline]
    pub(crate) fn rule(&mut self, count: u16, jifs: u32, latch: u16) -> (u16, bool) {
        let mut count = count;
        let mut relatch = false;
        // "VIA686a test code... reset the latch if count > max + 1"
        if count > latch {
            relatch = true;
            count = latch.wrapping_sub(1);
        }
        // "It's possible for count to appear to go the wrong way ... we
        // just do the simple thing now."
        if count > self.old_count && jifs == self.old_jifs {
            count = self.old_count;
        }
        self.old_count = count;
        self.old_jifs = jifs;
        (count, relatch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_latches() {
        assert_eq!(latch_for_hz(100), Ok(11932)); // HZ=100
        assert_eq!(latch_for_hz(250), Ok(4773));
        assert_eq!(latch_for_hz(1000), Ok(1193));
        assert_eq!(latch_for_hz(19), Ok(62799));
        assert_eq!(latch_for_hz(18), Err(Invalid::Frequency(18)));
        assert_eq!(latch_for_hz(0), Err(Invalid::Frequency(0)));
        assert_eq!(latch_for_hz(MAX_HZ), Ok(1));
        assert_eq!(
            latch_for_hz(MAX_HZ + 1),
            Err(Invalid::Frequency(MAX_HZ + 1))
        );
        assert_eq!(latch_for_hz(u32::MAX), Err(Invalid::Frequency(u32::MAX)));
    }

    /// Every rate up to just past [`MAX_HZ`] against Linux's formula
    /// (`(PIT_TICK_RATE + HZ/2) / HZ`, accepted when it is in `1..=0xffff`):
    /// with the Kani harness for the rejected domain, this covers every `u32`.
    #[test]
    fn latch_for_hz_exhaustive() {
        for hz in 1..=MAX_HZ + 2 {
            let linux = (u64::from(PIT_TICK_RATE) + u64::from(hz / 2)) / u64::from(hz);
            let want = if (1..=0xffff).contains(&linux) {
                Ok(linux as u16)
            } else {
                Err(Invalid::Frequency(hz))
            };
            assert_eq!(latch_for_hz(hz), want, "{hz}");
            if let Ok(l) = want {
                // Nearest count: |2*l*hz - 2*rate| <= hz.
                let v = 2 * u64::from(l) * u64::from(hz);
                assert!(v.abs_diff(2 * u64::from(PIT_TICK_RATE)) <= u64::from(hz));
            }
        }
        assert_eq!(ticks_to_ns(1_193_182), NSEC_PER_SEC);
        assert_eq!(ns_to_ticks(10_000_000), 11931);
    }

    #[test]
    fn clocksource_rule() {
        let mut state = ClocksourceState::new();
        let latch = 11932;
        let first = state.read(11000, 5, latch);
        assert_eq!(first.value, 5 * 11932 + 931);
        assert!(!first.relatch);
        // Same jiffy, count went up: clamped to the old count.
        let clamped = state.read(11500, 5, latch);
        assert_eq!(clamped.value, first.value);
        // Next jiffy, count may be anything.
        let next = state.read(11900, 6, latch);
        assert_eq!(next.value, 6 * 11932 + 31);
        // Above the latch: relatch and treat as `latch - 1`, which in the
        // same jiffy is above the old count and so clamps to it (Linux
        // applies both rules in this order).
        let over = state.read(20000, 6, latch);
        assert!(over.relatch);
        assert_eq!(over.value, next.value);
        // A count of exactly `latch` is one below the jiffy's base.
        let mut state = ClocksourceState::new();
        assert_eq!(state.read(latch, 7, latch).value, 7 * 11932 - 1);
        assert_eq!(state.read(latch, 0, latch).value, 0, "saturates at jiffy 0");
    }

    proptest! {
        #[test]
        fn latch_is_nearest(hz in 19u32..=PIT_TICK_RATE) {
            let l = latch_for_hz(hz).unwrap();
            let exact = f64::from(PIT_TICK_RATE) / f64::from(hz);
            prop_assert!((f64::from(l) - exact).abs() <= 0.5 + 1e-9, "{hz} {l} {exact}");
        }

        #[test]
        fn clocksource_value_stays_in_the_jiffy(reads in prop::collection::vec((0u16..=12000, 0u32..1000), 1..50)) {
            let latch = 11932u16;
            let mut s = ClocksourceState::new();
            for (count, jifs) in reads {
                let r = s.read(count, jifs, latch);
                prop_assert!(r.value + 1 >= u64::from(jifs) * u64::from(latch));
                prop_assert!(r.value < (u64::from(jifs) + 1) * u64::from(latch));
                prop_assert_eq!(r.relatch, count > latch);
            }
        }
    }
}
