//! The proleptic Gregorian calendar: what `rtc_time64_to_tm`,
//! `rtc_tm_to_time64`, `rtc_year_days`, `rtc_month_days` and
//! `rtc_valid_tm` in `drivers/rtc/lib.c` compute.
//!
//! Day counts use the closed-form civil-date conversion (Howard Hinnant's
//! `days_from_civil` / `civil_from_days`; Linux moved to an equivalent
//! closed form, Neri–Schneider, in 2021). Both directions are
//! branch-light integer arithmetic over `i64` day numbers, valid for
//! every year an RTC represents (and far beyond), negative years
//! included, and are proven inverse to each other over
//! `RTC_TIMESTAMP_BEGIN_0000..=RTC_TIMESTAMP_END_9999` in `proofs.rs`.

/// Seconds per day.
pub const SECS_PER_DAY: i64 = 86_400;

/// `RTC_TIMESTAMP_BEGIN_0000` (`include/linux/rtc.h`): 0000-01-01 00:00:00.
pub const RTC_TIMESTAMP_BEGIN_0000: i64 = -62_167_219_200;
/// `RTC_TIMESTAMP_BEGIN_1900`: 1900-01-01 00:00:00.
pub const RTC_TIMESTAMP_BEGIN_1900: i64 = -2_208_988_800;
/// `RTC_TIMESTAMP_BEGIN_2000`: 2000-01-01 00:00:00.
pub const RTC_TIMESTAMP_BEGIN_2000: i64 = 946_684_800;
/// `RTC_TIMESTAMP_END_2063`: 2063-12-31 23:59:59.
pub const RTC_TIMESTAMP_END_2063: i64 = 2_966_371_199;
/// `RTC_TIMESTAMP_END_2079`: 2079-12-31 23:59:59.
pub const RTC_TIMESTAMP_END_2079: i64 = 3_471_292_799;
/// `RTC_TIMESTAMP_END_2099`: 2099-12-31 23:59:59.
pub const RTC_TIMESTAMP_END_2099: i64 = 4_102_444_799;
/// `RTC_TIMESTAMP_END_2199`: 2199-12-31 23:59:59.
pub const RTC_TIMESTAMP_END_2199: i64 = 7_258_118_399;
/// `RTC_TIMESTAMP_END_9999`: 9999-12-31 23:59:59.
pub const RTC_TIMESTAMP_END_9999: i64 = 253_402_300_799;

/// A calendar date and time of day: the fields of `struct rtc_time`
/// (less `tm_wday`/`tm_yday`, which [`weekday`](Self::weekday) and
/// [`yday`](Self::yday) compute), numbered the way people number them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RtcTime {
    /// The year (`tm_year + 1900`); negative before year 0.
    pub year: i32,
    /// Month, 1 = January (`tm_mon + 1`).
    pub month: u8,
    /// Day of month, 1..=31 (`tm_mday`).
    pub day: u8,
    /// Hour, 0..=23 (`tm_hour`).
    pub hour: u8,
    /// Minute, 0..=59 (`tm_min`).
    pub min: u8,
    /// Second, 0..=59 (`tm_sec`).
    pub sec: u8,
}

impl RtcTime {
    /// 1970-01-01 00:00:00.
    pub const UNIX_EPOCH: Self = Self::new(1970, 1, 1, 0, 0, 0);

    /// A time from its fields, taken as given (check
    /// [`is_valid`](Self::is_valid) if they came from outside).
    #[inline]
    #[must_use]
    pub const fn new(year: i32, month: u8, day: u8, hour: u8, min: u8, sec: u8) -> Self {
        Self {
            year,
            month,
            day,
            hour,
            min,
            sec,
        }
    }

    /// `rtc_time64_to_tm`: the date and time `secs` seconds after the Unix
    /// epoch (negative for earlier).
    #[must_use]
    pub const fn from_secs(secs: i64) -> Self {
        let (days, hour, min, sec) = split_secs(secs);
        let (year, month, day) = civil_from_days(days);
        Self::new(year, month, day, hour, min, sec)
    }

    /// `rtc_tm_to_time64` (`mktime64`): seconds since the Unix epoch.
    /// Fields out of range extrapolate arithmetically, as `mktime64`'s
    /// do; validate first if they came from outside.
    #[must_use]
    pub const fn to_secs(&self) -> i64 {
        days_from_civil(self.year, self.month, self.day) * SECS_PER_DAY
            + self.hour as i64 * 3600
            + self.min as i64 * 60
            + self.sec as i64
    }

    /// `tm_wday`: 0 = Sunday. 1970-01-01 was a Thursday.
    #[must_use]
    pub const fn weekday(&self) -> u8 {
        (days_from_civil(self.year, self.month, self.day) + 4).rem_euclid(7) as u8
    }

    /// `tm_yday` (`rtc_year_days`): days since January 1st, 0-based.
    #[must_use]
    pub const fn yday(&self) -> u16 {
        year_days(self.day, self.month, self.year)
    }

    /// The calendar half of `rtc_valid_tm`: a real month, a day that month
    /// has in that year, and an in-range time of day. Any year is
    /// accepted; Linux's `tm_year < 70` refusal is a policy of its RTC
    /// core, which a driver applies through its range
    /// ([`RTC_TIMESTAMP_BEGIN_1900`] and friends).
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.month >= 1
            && self.month <= 12
            && self.day >= 1
            && self.day <= days_in_month(self.month, self.year)
            && self.hour < 24
            && self.min < 60
            && self.sec < 60
    }
}

/// `is_leap_year` (`include/linux/time.h`): the Gregorian rule.
#[inline]
#[must_use]
pub const fn is_leap_year(year: i32) -> bool {
    (year % 4 == 0 && year % 100 != 0) || year % 400 == 0
}

/// `rtc_month_days(month - 1, year)`: days in `month` (1..=12) of `year`;
/// 0 for a month out of range.
#[must_use]
pub const fn days_in_month(month: u8, year: i32) -> u8 {
    const DAYS: [u8; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    if month < 1 || month > 12 {
        return 0;
    }
    DAYS[(month - 1) as usize] + (month == 2 && is_leap_year(year)) as u8
}

/// `rtc_year_days(day, month - 1, year)`: the 0-based day of the year of
/// `day` (1..=31) in `month` (1..=12); 0 for a month out of range.
#[must_use]
pub const fn year_days(day: u8, month: u8, year: i32) -> u16 {
    const CUMUL: [u16; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    if month < 1 || month > 12 {
        return 0;
    }
    let leap = (month > 2 && is_leap_year(year)) as u16;
    (CUMUL[(month - 1) as usize] + leap + day as u16).saturating_sub(1)
}

/// Days from 1970-01-01 to the civil date `y`-`m`-`d` (negative before
/// it). `m` is 1..=12 and `d` 1..=31; out-of-range values extrapolate
/// arithmetically rather than failing, like `mktime64`.
#[must_use]
pub const fn days_from_civil(y: i32, m: u8, d: u8) -> i64 {
    let y = y as i64 - if m <= 2 { 1 } else { 0 };
    let era = y.div_euclid(400);
    // Within an era 32 bits do, and dividing them is cheap on any CPU.
    let yoe = (y - era * 400) as i32; // [0, 399]
    let m = m as i32;
    let mp = if m > 2 { m - 3 } else { m + 9 }; // March = 0
    let doy = (153 * mp + 2) / 5 + d as i32 - 1; // [0, 365]
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy; // [0, 146096]
    era * 146_097 + doe as i64 - 719_468
}

/// The civil date `z` days after 1970-01-01: `(year, month 1..=12, day 1..=31)`.
#[must_use]
pub const fn civil_from_days(z: i64) -> (i32, u8, u8) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = (z - era * 146_097).cast_unsigned() as u32; // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365; // [0, 399]
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = (doy - (153 * mp + 2) / 5 + 1) as u8; // [1, 31]
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u8; // [1, 12]
    ((y + if m <= 2 { 1 } else { 0 }) as i32, m, d)
}

/// The first half of `rtc_time64_to_tm`: whole days since the epoch
/// (floored, so negative times fall on the previous day) and the time of
/// day as `(hour, minute, second)`.
#[must_use]
pub const fn split_secs(secs: i64) -> (i64, u8, u8, u8) {
    let days = secs.div_euclid(SECS_PER_DAY);
    // The remainder from the quotient (one division, not two), in 0..86400.
    let rem = (secs - days * SECS_PER_DAY).cast_unsigned() as u32;
    (
        days,
        (rem / 3600) as u8,
        (rem % 3600 / 60) as u8,
        (rem % 60) as u8,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// `mktime64` (`kernel/time/time.c`) as Linux writes it: the Gauss
    /// formula, an independent model of [`days_from_civil`].
    fn mktime64(year0: i64, mon0: i64, day: i64, hour: i64, min: i64, sec: i64) -> i64 {
        let (mut year, mut mon) = (year0, mon0 - 2);
        if mon <= 0 {
            mon += 12;
            year -= 1;
        }
        let days = year / 4 - year / 100 + year / 400 + 367 * mon / 12 + day + year * 365 - 719_499;
        ((days * 24 + hour) * 60 + min) * 60 + sec
    }

    #[test]
    fn split_secs_covers_the_rtc_range() {
        // RTC_TIMESTAMP_BEGIN_0000 and _END_9999: floored division is
        // monotonic, so the ends bound every day count in between, and both
        // lie inside the Kani harness civil_days_roundtrip's range.
        let (lo, ..) = split_secs(RTC_TIMESTAMP_BEGIN_0000);
        let (hi, h, m, s) = split_secs(RTC_TIMESTAMP_END_9999);
        assert_eq!((lo, hi), (-719_528, 2_932_896));
        assert!(lo > -800_000 && hi < 3_000_000);
        assert_eq!((h, m, s), (23, 59, 59));
        assert_eq!(split_secs(-1), (-1, 23, 59, 59));
        assert_eq!(split_secs(86_399), (0, 23, 59, 59));
        assert_eq!(split_secs(86_400), (1, 0, 0, 0));
    }

    #[test]
    fn epoch_and_known_dates() {
        assert_eq!(RtcTime::UNIX_EPOCH.to_secs(), 0);
        assert_eq!(RtcTime::from_secs(0), RtcTime::UNIX_EPOCH);
        assert_eq!(RtcTime::UNIX_EPOCH.weekday(), 4, "Thursday");
        let t = RtcTime::new(2000, 2, 29, 12, 34, 56);
        assert_eq!(t.to_secs(), 951_827_696);
        assert_eq!(RtcTime::from_secs(951_827_696), t);
        assert_eq!(t.weekday(), 2, "Tuesday");
        assert_eq!(t.yday(), 59);
        assert!(t.is_valid());
        let t = RtcTime::new(2024, 11, 14, 12, 34, 56);
        assert_eq!(t.to_secs(), 1_731_587_696);
        assert_eq!(t.weekday(), 4);
        // u32::MAX seconds: 2106-02-07 06:28:15 (the ARM PL031 range_max).
        assert_eq!(
            RtcTime::from_secs(i64::from(u32::MAX)),
            RtcTime::new(2106, 2, 7, 6, 28, 15)
        );
        assert_eq!(
            RtcTime::from_secs(-1),
            RtcTime::new(1969, 12, 31, 23, 59, 59)
        );
        let ends = [
            (RTC_TIMESTAMP_BEGIN_0000, RtcTime::new(0, 1, 1, 0, 0, 0)),
            (RTC_TIMESTAMP_BEGIN_1900, RtcTime::new(1900, 1, 1, 0, 0, 0)),
            (RTC_TIMESTAMP_BEGIN_2000, RtcTime::new(2000, 1, 1, 0, 0, 0)),
            (
                RTC_TIMESTAMP_END_2063,
                RtcTime::new(2063, 12, 31, 23, 59, 59),
            ),
            (
                RTC_TIMESTAMP_END_2079,
                RtcTime::new(2079, 12, 31, 23, 59, 59),
            ),
            (
                RTC_TIMESTAMP_END_2099,
                RtcTime::new(2099, 12, 31, 23, 59, 59),
            ),
            (
                RTC_TIMESTAMP_END_2199,
                RtcTime::new(2199, 12, 31, 23, 59, 59),
            ),
            (
                RTC_TIMESTAMP_END_9999,
                RtcTime::new(9999, 12, 31, 23, 59, 59),
            ),
        ];
        for (secs, t) in ends {
            assert_eq!(t.to_secs(), secs, "{t:?}");
            assert_eq!(RtcTime::from_secs(secs), t);
        }
    }

    #[test]
    fn month_lengths_and_validity() {
        assert_eq!(days_in_month(2, 2000), 29);
        assert_eq!(days_in_month(2, 1900), 28);
        assert_eq!(days_in_month(2, 2024), 29);
        assert_eq!(days_in_month(12, 2023), 31);
        assert_eq!(days_in_month(0, 2023), 0);
        assert_eq!(days_in_month(13, 2023), 0);
        assert_eq!(year_days(1, 1, 2023), 0);
        assert_eq!(year_days(31, 12, 2023), 364);
        assert_eq!(year_days(31, 12, 2024), 365);
        assert_eq!(year_days(1, 3, 2024), 60);
        assert_eq!(year_days(1, 13, 2024), 0);
        assert_eq!(year_days(0, 1, 2024), 0, "day 0 saturates");
        let e = RtcTime::UNIX_EPOCH;
        assert!(
            !RtcTime {
                day: 30,
                month: 2,
                ..e
            }
            .is_valid()
        );
        assert!(!RtcTime { hour: 24, ..e }.is_valid());
        assert!(!RtcTime { month: 0, ..e }.is_valid());
        assert!(!RtcTime::new(2023, 2, 29, 0, 0, 0).is_valid());
        assert!(RtcTime::new(1969, 12, 31, 0, 0, 0).is_valid());
        assert!(is_leap_year(2000) && !is_leap_year(1900) && is_leap_year(2024));
        assert!(!is_leap_year(2023) && is_leap_year(0) && is_leap_year(-4));
        assert!(RtcTime::new(2024, 1, 1, 0, 0, 0) < RtcTime::new(2024, 1, 2, 0, 0, 0));
    }

    proptest! {
        /// Seconds -> date -> seconds is the identity over 0000..=9999.
        #[test]
        fn secs_roundtrip(secs in RTC_TIMESTAMP_BEGIN_0000..=RTC_TIMESTAMP_END_9999) {
            let t = RtcTime::from_secs(secs);
            prop_assert!(t.is_valid(), "{t:?}");
            prop_assert_eq!(t.to_secs(), secs);
            let next = RtcTime::from_secs(secs + SECS_PER_DAY);
            prop_assert_eq!(next.weekday(), (t.weekday() + 1) % 7);
        }

        /// Day counts invert for every civil date.
        #[test]
        fn days_roundtrip(z in -1_000_000i64..1_000_000) {
            let (y, m, d) = civil_from_days(z);
            prop_assert!((1..=12).contains(&m));
            prop_assert!(d >= 1 && d <= days_in_month(m, y));
            prop_assert_eq!(days_from_civil(y, m, d), z);
        }

        /// `to_secs` agrees with Linux's `mktime64` from 1970 on (where
        /// its truncating divisions are floors).
        #[test]
        fn to_secs_is_mktime64(y in 1970i32..10_000, m in 1u8..=12, d in 1u8..=28,
                               h in 0u8..24, mi in 0u8..60, s in 0u8..60) {
            let t = RtcTime::new(y, m, d, h, mi, s);
            prop_assert_eq!(
                t.to_secs(),
                mktime64(y.into(), m.into(), d.into(), h.into(), mi.into(), s.into())
            );
            prop_assert_eq!(RtcTime::from_secs(t.to_secs()), t);
        }

        /// The day of the year counts days since January 1st.
        #[test]
        fn yday_counts_from_january(y in -1000i32..4000, m in 1u8..=12, d in 1u8..=28) {
            let t = RtcTime::new(y, m, d, 0, 0, 0);
            let jan1 = days_from_civil(y, 1, 1);
            prop_assert_eq!(i64::from(t.yday()), days_from_civil(y, m, d) - jan1);
        }
    }
}
