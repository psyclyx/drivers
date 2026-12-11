//! Calendar arithmetic: what `rtc_time64_to_tm`, `rtc_tm_to_time64`,
//! `rtc_year_days`, `rtc_month_days` and `rtc_valid_tm` in
//! `drivers/rtc/lib.c` do, over a proleptic Gregorian calendar.
//!
//! Day counts use the closed-form civil-date conversion (Howard Hinnant's
//! `days_from_civil` / `civil_from_days`; Linux moved to an equivalent
//! closed form, Richards' algorithm, in 2021). Both directions are
//! branch-light integer math and are proven inverse to each other over a
//! bounded range in `proofs.rs`.

/// A calendar date and time of day, as `struct rtc_time` holds it but
/// with the human year and a 1-based month.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DateTime {
    /// Full year (`tm_year + 1900`); may be negative on the ST v2 range.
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

/// Seconds per day.
pub const SECS_PER_DAY: i64 = 86_400;

impl DateTime {
    /// 1970-01-01 00:00:00.
    pub const UNIX_EPOCH: Self = Self {
        year: 1970,
        month: 1,
        day: 1,
        hour: 0,
        min: 0,
        sec: 0,
    };

    /// `rtc_time64_to_tm`: the date and time `secs` seconds after the Unix
    /// epoch (negative for earlier).
    #[must_use]
    pub const fn from_secs(secs: i64) -> Self {
        let (days, hour, min, sec) = split_secs(secs);
        let (year, month, day) = civil_from_days(days);
        Self {
            year,
            month,
            day,
            hour,
            min,
            sec,
        }
    }

    /// `rtc_tm_to_time64` (`mktime64`): seconds since the Unix epoch. The
    /// fields are taken as given; validate with [`is_valid`](Self::is_valid)
    /// first if they came from outside.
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

    /// `rtc_valid_tm`: every field in range for its month and year.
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

/// `is_leap_year`.
#[inline]
#[must_use]
pub const fn is_leap_year(year: i32) -> bool {
    (year % 4 == 0 && year % 100 != 0) || year % 400 == 0
}

/// `rtc_month_days(month - 1, year)`: days in `month` (1..=12) of `year`.
/// Returns 0 for a month out of range.
#[must_use]
pub const fn days_in_month(month: u8, year: i32) -> u8 {
    const DAYS: [u8; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    if month < 1 || month > 12 {
        return 0;
    }
    DAYS[(month - 1) as usize]
        + if month == 2 && is_leap_year(year) {
            1
        } else {
            0
        }
}

/// `rtc_year_days(day, month - 1, year)`: the 0-based day of the year.
#[must_use]
pub const fn year_days(day: u8, month: u8, year: i32) -> u16 {
    const CUMUL: [u16; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    if month < 1 || month > 12 {
        return 0;
    }
    let leap = (month > 2 && is_leap_year(year)) as u16;
    CUMUL[(month - 1) as usize] + leap + day as u16 - 1
}

/// Days from 1970-01-01 to the given civil date (negative before it).
/// `m` is 1..=12 and `d` 1..=31; out-of-range values extrapolate
/// arithmetically rather than failing, like `mktime64`.
#[must_use]
pub const fn days_from_civil(y: i32, m: u8, d: u8) -> i64 {
    let y = y as i64 - if m <= 2 { 1 } else { 0 };
    let era = y.div_euclid(400);
    let yoe = y - era * 400; // [0, 399]
    let m = m as i64;
    let mp = if m > 2 { m - 3 } else { m + 9 }; // March = 0
    let doy = (153 * mp + 2) / 5 + d as i64 - 1; // [0, 365]
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy; // [0, 146096]
    era * 146_097 + doe - 719_468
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

/// The civil date `z` days after 1970-01-01: `(year, month 1..=12, day 1..=31)`.
#[must_use]
pub const fn civil_from_days(z: i64) -> (i32, u8, u8) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097; // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365; // [0, 399]
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = (doy - (153 * mp + 2) / 5 + 1).cast_unsigned() as u8; // [1, 31]
    let m = if mp < 10 { mp + 3 } else { mp - 9 }.cast_unsigned() as u8; // [1, 12]
    ((y + if m <= 2 { 1 } else { 0 }) as i32, m, d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn split_secs_covers_the_st_range() {
        // RTC_TIMESTAMP_BEGIN_0000 and _END_9999: floored division is
        // monotonic, so the ends bound every day count in between, and both
        // lie inside the Kani harness civil_days_roundtrip's range.
        let (lo, ..) = split_secs(-62_167_219_200);
        let (hi, h, m, s) = split_secs(253_402_300_799);
        assert_eq!((lo, hi), (-719_528, 2_932_896));
        assert!(lo > -800_000 && hi < 3_000_000);
        assert_eq!((h, m, s), (23, 59, 59));
        assert_eq!(split_secs(-1), (-1, 23, 59, 59));
        assert_eq!(split_secs(86_399), (0, 23, 59, 59));
        assert_eq!(split_secs(86_400), (1, 0, 0, 0));
    }

    #[test]
    fn epoch_and_known_dates() {
        assert_eq!(DateTime::UNIX_EPOCH.to_secs(), 0);
        assert_eq!(DateTime::from_secs(0), DateTime::UNIX_EPOCH);
        assert_eq!(DateTime::UNIX_EPOCH.weekday(), 4, "Thursday");
        // 2000-02-29 12:34:56 (a leap day) = 951827696.
        let t = DateTime {
            year: 2000,
            month: 2,
            day: 29,
            hour: 12,
            min: 34,
            sec: 56,
        };
        assert_eq!(t.to_secs(), 951_827_696);
        assert_eq!(DateTime::from_secs(951_827_696), t);
        assert_eq!(t.weekday(), 2, "Tuesday");
        assert_eq!(t.yday(), 59);
        assert!(t.is_valid());
        // u32::MAX seconds: 2106-02-07 06:28:15 (the ARM PL031 range_max).
        let max = DateTime::from_secs(i64::from(u32::MAX));
        assert_eq!((max.year, max.month, max.day), (2106, 2, 7));
        assert_eq!((max.hour, max.min, max.sec), (6, 28, 15));
        // Before the epoch.
        let b = DateTime::from_secs(-1);
        assert_eq!(
            (b.year, b.month, b.day, b.hour, b.min, b.sec),
            (1969, 12, 31, 23, 59, 59)
        );
        assert_eq!(b.to_secs(), -1);
        // RTC_TIMESTAMP_BEGIN_0000 and END_9999.
        let y0 = DateTime {
            year: 0,
            month: 1,
            day: 1,
            hour: 0,
            min: 0,
            sec: 0,
        };
        assert_eq!(y0.to_secs(), -62_167_219_200);
        let y9999 = DateTime {
            year: 9999,
            month: 12,
            day: 31,
            hour: 23,
            min: 59,
            sec: 59,
        };
        assert_eq!(y9999.to_secs(), 253_402_300_799);
        assert_eq!(DateTime::from_secs(253_402_300_799), y9999);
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
        assert!(
            !DateTime {
                day: 30,
                month: 2,
                ..DateTime::UNIX_EPOCH
            }
            .is_valid()
        );
        assert!(
            !DateTime {
                hour: 24,
                ..DateTime::UNIX_EPOCH
            }
            .is_valid()
        );
        assert!(
            !DateTime {
                month: 0,
                ..DateTime::UNIX_EPOCH
            }
            .is_valid()
        );
        assert!(
            is_leap_year(2000) && !is_leap_year(1900) && is_leap_year(2024) && !is_leap_year(2023)
        );
    }

    proptest! {
        /// Seconds -> date -> seconds is the identity over the full ST v2 range.
        #[test]
        fn secs_roundtrip(secs in -62_167_219_200i64..=253_402_300_799) {
            let t = DateTime::from_secs(secs);
            prop_assert!(t.is_valid(), "{t:?}");
            prop_assert_eq!(t.to_secs(), secs);
            // Weekday advances by one per day.
            let next = DateTime::from_secs(secs + SECS_PER_DAY);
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
    }
}
