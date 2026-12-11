//! Local APIC timer arithmetic: the divide configuration register, Linux's
//! fixed divisors, nanosecond conversions, the calibration result and the
//! TSC-deadline target. `arch/x86/kernel/apic/apic.c`: `__setup_APIC_LVTT`,
//! `lapic_next_deadline`, `calibrate_APIC_clock`.

use crate::regs::Tdcr;

/// `APIC_DIVISOR`: Linux runs the one-shot and periodic timer at the bus
/// clock divided by 16.
pub const APIC_DIVISOR: u32 = 16;
/// `TSC_DIVISOR`: the TSC-deadline clockevent counts in units of 8 TSC
/// cycles (`tsc + delta * TSC_DIVISOR`).
pub const TSC_DIVISOR: u64 = 8;
/// The calibration window: `LAPIC_CAL_LOOPS` (`HZ / 10`) jiffies, 100 ms.
pub const CALIBRATION_NS: u64 = 100_000_000;
/// `calibrate_APIC_clock`'s sanity bound: `lapic_timer_period < 1000000 /
/// HZ` clocks per jiffy is "APIC frequency too slow", i.e. a bus clock
/// below 1 MHz.
pub const MIN_TIMER_HZ: u64 = 1_000_000;

/// A timer divide value (`APIC_TDR_DIV_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Divide {
    /// `APIC_TDR_DIV_1`.
    By1,
    /// `APIC_TDR_DIV_2`.
    By2,
    /// `APIC_TDR_DIV_4`.
    By4,
    /// `APIC_TDR_DIV_8`.
    By8,
    /// `APIC_TDR_DIV_16`.
    By16,
    /// `APIC_TDR_DIV_32`.
    By32,
    /// `APIC_TDR_DIV_64`.
    By64,
    /// `APIC_TDR_DIV_128`.
    By128,
}

impl Divide {
    /// Every value, ascending.
    pub const ALL: [Self; 8] = [
        Self::By1,
        Self::By2,
        Self::By4,
        Self::By8,
        Self::By16,
        Self::By32,
        Self::By64,
        Self::By128,
    ];

    /// The divisor.
    #[must_use]
    #[inline]
    pub const fn value(self) -> u32 {
        match self {
            Self::By1 => 1,
            Self::By2 => 2,
            Self::By4 => 4,
            Self::By8 => 8,
            Self::By16 => 16,
            Self::By32 => 32,
            Self::By64 => 64,
            Self::By128 => 128,
        }
    }

    /// The `APIC_TDCR` bits (0, 1 and 3): `APIC_TDR_DIV_2` = 0 ..
    /// `APIC_TDR_DIV_128` = `0xA`, `APIC_TDR_DIV_1` = `0xB`.
    #[must_use]
    #[inline]
    pub const fn bits(self) -> u32 {
        // The three-bit code is log2(div) - 1 modulo 8; its bit 2 lives in
        // register bit 3.
        let code = (self.value().trailing_zeros() + 7) % 8;
        (code & 3) | (code & 4) << 1
    }

    /// Decode `APIC_TDCR` (bit 2, the 82489DX base divider, is ignored).
    #[must_use]
    #[inline]
    pub const fn from_tdcr(t: Tdcr) -> Self {
        let code = t.get(Tdcr::DIV_LO) | t.get(Tdcr::DIV_HI) << 2;
        Self::ALL[((code + 1) % 8) as usize]
    }

    /// `__setup_APIC_LVTT`'s read-modify-write: clear `APIC_TDR_DIV_1 |
    /// APIC_TDR_DIV_TMBASE`, then or in this divide value.
    #[must_use]
    #[inline]
    pub const fn apply(self, old: Tdcr) -> Tdcr {
        Tdcr((old.0 & !(0xb | 0x4)) | self.bits())
    }
}

/// Timer counts for `ns` at a counting rate of `hz` (after the divider),
/// rounded down and saturated at `u32::MAX` (a longer interval needs the
/// caller to re-arm).
#[must_use]
#[inline]
pub const fn ns_to_counts(hz: u64, ns: u64) -> u32 {
    let c = (ns as u128 * hz as u128) / 1_000_000_000;
    if c > u32::MAX as u128 {
        u32::MAX
    } else {
        c as u32
    }
}

/// Nanoseconds for `counts` at `hz`, rounded down (`hz` zero gives zero).
#[must_use]
#[inline]
pub const fn counts_to_ns(hz: u64, counts: u32) -> u64 {
    if hz == 0 {
        return 0;
    }
    ((counts as u128 * 1_000_000_000) / hz as u128) as u64
}

/// The input (bus) clock that counted `delta` timer counts at divide
/// `div` over `window_ns`: `calibrate_APIC_clock`'s `lapic_timer_period =
/// delta * APIC_DIVISOR / LAPIC_CAL_LOOPS`, per second. Zero for a zero
/// window.
#[must_use]
#[inline]
pub const fn bus_hz(delta: u32, div: Divide, window_ns: u64) -> u64 {
    if window_ns == 0 {
        return 0;
    }
    ((delta as u128 * div.value() as u128 * 1_000_000_000) / window_ns as u128) as u64
}

/// `lapic_next_deadline`: the `MSR_IA32_TSC_DEADLINE` value for a
/// clockevent `delta` (in `TSC_DIVISOR` units) from `tsc` (saturating,
/// where Linux's `u64` sum would wrap after 2^64 cycles).
#[must_use]
#[inline]
pub const fn tsc_deadline(tsc: u64, delta: u64) -> u64 {
    tsc.saturating_add(delta.saturating_mul(TSC_DIVISOR))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_divide_codes() {
        // apicdef.h APIC_TDR_DIV_*.
        let want = [0xb, 0x0, 0x1, 0x2, 0x3, 0x8, 0x9, 0xa];
        for (d, w) in Divide::ALL.iter().zip(want) {
            assert_eq!(d.bits(), w, "{d:?}");
            assert_eq!(Divide::from_tdcr(Tdcr(w)), *d);
            assert_eq!(Divide::from_tdcr(Tdcr(w | 4)), *d);
        }
        assert_eq!(Divide::By16.apply(Tdcr(0xffff_ffff)).0, 0xffff_fff3);
        assert_eq!(ns_to_counts(62_500_000, 1_000_000), 62_500);
        assert_eq!(ns_to_counts(1_000_000_000, u64::MAX), u32::MAX);
        assert_eq!(counts_to_ns(62_500_000, 62_500), 1_000_000);
        assert_eq!(counts_to_ns(0, 5), 0);
        // QEMU: 1 GHz bus, divide 16, 100 ms → 6.25M counts.
        assert_eq!(
            bus_hz(6_250_000, Divide::By16, CALIBRATION_NS),
            1_000_000_000
        );
        assert_eq!(bus_hz(1, Divide::By1, 0), 0);
        assert_eq!(tsc_deadline(100, 3), 124);
        assert_eq!(tsc_deadline(u64::MAX - 1, 3), u64::MAX);
    }

    proptest! {
        #[test]
        fn divide_roundtrips_and_preserves_other_bits(old: u32, i in 0usize..8) {
            let d = Divide::ALL[i];
            let t = d.apply(Tdcr(old));
            prop_assert_eq!(Divide::from_tdcr(t), d);
            prop_assert_eq!(t.0 & !0xf, old & !0xf);
            prop_assert_eq!(t.0 & 4, 0);
        }

        #[test]
        fn conversions_are_monotone_and_close(hz in 1u64..10_000_000_000, ns in 0u64..10_000_000_000) {
            let c = ns_to_counts(hz, ns);
            let back = counts_to_ns(hz, c);
            if c < u32::MAX {
                // Rounding down loses less than one count.
                prop_assert!(back <= ns);
                prop_assert!(ns - back <= 1_000_000_000u64.div_ceil(hz));
            }
            prop_assert!(ns_to_counts(hz, ns + 1) >= c);
        }
    }
}
