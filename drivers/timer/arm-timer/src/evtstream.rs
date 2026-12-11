//! The event stream and EL0 access control (`CNTKCTL_EL1`): the pure
//! parts of `arch_timer_configure_evtstream`, `arch_timer_evtstrm_enable`
//! and `arch_counter_set_user_access`.
//!
//! The event stream wakes a `wfe` every `2^(EVNTI+1)` counter ticks; Linux
//! aims for one event per 100 µs so busy-wait loops can `wfe` instead of
//! spinning.

use crate::regs::Cntkctl;

/// `ARCH_TIMER_EVT_STREAM_PERIOD_US`.
pub const EVT_STREAM_PERIOD_US: u32 = 100;
/// `ARCH_TIMER_EVT_STREAM_FREQ`: events per second.
pub const EVT_STREAM_FREQ: u32 = 1_000_000 / EVT_STREAM_PERIOD_US;

/// `arch_timer_configure_evtstream`: the counter bit whose toggling gives
/// the closest power-of-two approximation of one event per 100 µs. The
/// stream can run at most at half the counter frequency, hence the `/ 2`;
/// the result is the `fls`-based rounding Linux does and is not yet
/// clamped to the 4-bit field (see [`cntkctl_for_evtstream`]).
#[must_use]
pub const fn evtstream_divider(rate: u32) -> u32 {
    let div = rate / EVT_STREAM_FREQ / 2;
    if div == 0 {
        return 0;
    }
    // fls(div) - 1: the index of the highest set bit.
    let lsb = div.ilog2();
    // If the next lower bit is set, round up to the next power of two.
    if lsb > 0 && div & (1 << (lsb - 1)) != 0 {
        lsb + 1
    } else {
        lsb
    }
}

/// `arch_timer_evtstrm_enable(divider)`: `CNTKCTL` with the event stream on
/// at `divider`. With FEAT_ECV (`has_ecv`) a divider above 15 uses the
/// scaled encoding (`EVNTIS`, trigger bit `EVNTI + 8`); otherwise the
/// divider is clamped to 15.
#[must_use]
pub fn cntkctl_for_evtstream(cntkctl: Cntkctl, divider: u32, has_ecv: bool) -> Cntkctl {
    let mut divider = divider;
    let mut v = cntkctl.without(Cntkctl::EVNTIS);
    if has_ecv && divider > 15 {
        v = v.with(Cntkctl::EVNTIS, 1);
        divider -= 8;
    }
    let divider = divider.min(15);
    v.without(Cntkctl::EVNTI)
        .with(Cntkctl::EVNTI, divider)
        .with(Cntkctl::EVNTEN, 1)
}

/// `arch_counter_set_user_access`: no EL0 access to the timers or the
/// physical counter, event stream off, and the virtual counter readable
/// from EL0 unless it needs an erratum workaround (`vct_access`).
#[must_use]
pub fn cntkctl_user_access(cntkctl: Cntkctl, vct_access: bool) -> Cntkctl {
    let v = cntkctl
        .without(Cntkctl::EL0PTEN)
        .without(Cntkctl::EL0VTEN)
        .without(Cntkctl::EL0VCTEN)
        .without(Cntkctl::EVNTEN)
        .without(Cntkctl::EL0PCTEN);
    if vct_access {
        v.with(Cntkctl::EL0VCTEN, 1)
    } else {
        v
    }
}

/// The event period in counter ticks for a programmed `CNTKCTL`
/// (`2^(EVNTI + 1)`, or `2^(EVNTI + 9)` with `EVNTIS`).
#[must_use]
pub fn evtstream_period_ticks(cntkctl: Cntkctl) -> u64 {
    let shift = cntkctl.get(Cntkctl::EVNTI)
        + 1
        + if cntkctl.is_set(Cntkctl::EVNTIS) {
            8
        } else {
            0
        };
    1u64 << shift
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        // 62.5 MHz (QEMU virt): div = 3125 -> fls 12 -> bit 10 set -> 12.
        assert_eq!(evtstream_divider(62_500_000), 12);
        // 24 MHz: div 1200 -> lsb 10, bit 9 clear -> 10.
        assert_eq!(evtstream_divider(24_000_000), 10);
        // 1 GHz: div 50000 -> lsb 15, bit 14 (16384) set -> 16, clamps to 15 without ECV.
        assert_eq!(evtstream_divider(1_000_000_000), 16);
        assert_eq!(evtstream_divider(0), 0);
        assert_eq!(evtstream_divider(10_000), 0);
        let k = cntkctl_for_evtstream(Cntkctl(0), 16, false);
        assert_eq!(k.get(Cntkctl::EVNTI), 15);
        assert!(k.is_set(Cntkctl::EVNTEN) && !k.is_set(Cntkctl::EVNTIS));
        let k = cntkctl_for_evtstream(Cntkctl(0), 16, true);
        assert_eq!(k.get(Cntkctl::EVNTI), 8);
        assert!(k.is_set(Cntkctl::EVNTIS));
        assert_eq!(evtstream_period_ticks(k), 1 << 17);
        assert_eq!(
            evtstream_period_ticks(cntkctl_for_evtstream(Cntkctl(0), 12, false)),
            1 << 13
        );
        let u = cntkctl_user_access(Cntkctl(0x3ff), true);
        assert_eq!(u.0, Cntkctl::EL0VCTEN.mask() | (0xf << 4) | (1 << 3));
        let u = cntkctl_user_access(Cntkctl(0x3ff), false);
        assert_eq!(u.0, (0xf << 4) | (1 << 3));
    }

    proptest! {
        /// `2^d` is within a factor of two of the ideal divisor.
        #[test]
        fn divider_is_the_closest_power_of_two(rate: u32) {
            let d = evtstream_divider(rate);
            let div = u64::from(rate / EVT_STREAM_FREQ / 2);
            if div == 0 {
                prop_assert_eq!(d, 0);
            } else {
                prop_assert!(1u64 << d <= 2 * div);
                prop_assert!(1u64 << (d - 1) <= div || d == 0);
                prop_assert!(d <= 31);
            }
        }

        /// The encoded field is always in range and the stream enabled.
        #[test]
        fn encoding_fits(init: u32, divider in 0u32..40, ecv: bool) {
            let k = cntkctl_for_evtstream(Cntkctl(init), divider, ecv);
            prop_assert!(k.is_set(Cntkctl::EVNTEN));
            prop_assert!(k.get(Cntkctl::EVNTI) <= 15);
            prop_assert_eq!(k.is_set(Cntkctl::EVNTIS), ecv && divider > 15);
            // Other bits untouched.
            let keep = !(Cntkctl::EVNTI.mask() | Cntkctl::EVNTEN.mask() | Cntkctl::EVNTIS.mask());
            prop_assert_eq!(k.0 & keep, init & keep);
        }
    }
}
