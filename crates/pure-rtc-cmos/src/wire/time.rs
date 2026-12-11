//! Broken-down time and the calendar arithmetic of `drivers/rtc/lib.c`
//! and `kernel/time/time.c`.
//!
//! [`RtcTime`] follows `struct rtc_time`: the month is 0-based and the
//! year counts from 1900, so the register layer's `tm_mon--` and
//! `+ 100` fix-ups (`mc146818_get_time`) are visible rather than hidden.

/// `struct rtc_time`, the fields the RTC carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RtcTime {
    /// `tm_sec`, 0..=59.
    pub sec: u8,
    /// `tm_min`, 0..=59.
    pub min: u8,
    /// `tm_hour`, 0..=23.
    pub hour: u8,
    /// `tm_mday`, 1..=31.
    pub mday: u8,
    /// `tm_mon`, 0..=11 (January is 0, as in `struct rtc_time`).
    pub mon: u8,
    /// `tm_year`, years since 1900 (2024 is 124).
    pub year: u16,
}

impl RtcTime {
    /// A time from calendar values: `year` is the full year (2024),
    /// `month` is 1..=12.
    #[must_use]
    pub const fn civil(year: u16, month: u8, day: u8, hour: u8, min: u8, sec: u8) -> Self {
        Self {
            sec,
            min,
            hour,
            mday: day,
            mon: month.wrapping_sub(1),
            year: year.wrapping_sub(1900),
        }
    }

    /// The full year (`tm_year + 1900`).
    #[inline]
    #[must_use]
    pub const fn full_year(&self) -> u32 {
        self.year as u32 + 1900
    }

    /// The month 1..=12.
    #[inline]
    #[must_use]
    pub const fn month(&self) -> u8 {
        self.mon.wrapping_add(1)
    }

    /// `rtc_valid_tm`: is this a real date and time? (`tm_year >= 70`, a
    /// real month, a day the month has, hour/min/sec in range.)
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.year >= 70
            && self.mon < 12
            && self.mday >= 1
            && self.mday <= month_days(self.mon, self.full_year())
            && self.hour < 24
            && self.min < 60
            && self.sec < 60
    }

    /// `rtc_tm_to_time64`: seconds since 1970-01-01 00:00:00 UTC.
    #[must_use]
    pub const fn to_time64(&self) -> i64 {
        mktime64(
            self.full_year(),
            self.mon as u32 + 1,
            self.mday as u32,
            self.hour as u32,
            self.min as u32,
            self.sec as u32,
        )
    }

    /// `rtc_time64_to_tm`.
    #[must_use]
    pub const fn from_time64(time: i64) -> Self {
        time64_to_tm(time).time
    }
}

/// `is_leap_year` (`include/linux/time.h`), on a full year.
#[inline]
#[must_use]
pub const fn is_leap_year(year: u32) -> bool {
    (year.is_multiple_of(4) && !year.is_multiple_of(100)) || year.is_multiple_of(400)
}

/// `rtc_month_days(month, year)`: days in a 0-based `month` of a full
/// `year`. Months above 11 report 0.
#[must_use]
pub const fn month_days(month: u8, year: u32) -> u8 {
    const DAYS: [u8; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    if month >= 12 {
        return 0;
    }
    DAYS[month as usize] + (is_leap_year(year) && month == 1) as u8
}

/// `rtc_year_days(day, month, year)`: 0-based day of the year of a
/// 1-based `day` in a 0-based `month`.
#[must_use]
pub const fn year_days(day: u8, month: u8, year: u32) -> u16 {
    const YDAYS: [[u16; 13]; 2] = [
        [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334, 365],
        [0, 31, 60, 91, 121, 152, 182, 213, 244, 274, 305, 335, 366],
    ];
    let m = if month > 12 { 12 } else { month as usize };
    YDAYS[is_leap_year(year) as usize][m] + day as u16 - 1
}

/// `mktime64` (`kernel/time/time.c`): Gregorian date to seconds since the
/// epoch. "Converts Gregorian date to seconds since 1970-01-01 00:00:00.
/// Assumes input in normal date format, i.e. 1980-12-31 23:59:59 =>
/// year=1980, mon=12, day=31, hour=23, min=59, sec=59." `mon0` is 1..=12.
#[must_use]
pub const fn mktime64(year0: u32, mon0: u32, day: u32, hour: u32, min: u32, sec: u32) -> i64 {
    let mut year = year0 as i64;
    // 1..12 -> 11,12,1..10: put February last so a leap day counts in the
    // right year (the Gauss algorithm as Linux writes it).
    let mut mon = mon0 as i64 - 2;
    if mon <= 0 {
        mon += 12;
        year -= 1;
    }
    let days =
        year / 4 - year / 100 + year / 400 + 367 * mon / 12 + day as i64 + year * 365 - 719_499;
    ((days * 24 + hour as i64) * 60 + min as i64) * 60 + sec as i64
}

/// What [`time64_to_tm`] computes beyond the [`RtcTime`] fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BrokenDown {
    /// The date and time.
    pub time: RtcTime,
    /// `tm_wday`: 0 = Sunday.
    pub wday: u8,
    /// `tm_yday`: 1-based day of the year, as `rtc_time64_to_tm` fills it
    /// (`day_of_year + 1`).
    pub yday: u16,
}

/// `rtc_time64_to_tm` (`drivers/rtc/lib.c`): seconds since the epoch to
/// a broken-down time, by the Neri–Schneider algorithm ("Euclidean
/// affine functions and their application to calendar algorithms", Softw
/// Pract Exper 2023). Works for dates from 0000-03-01; earlier inputs are
/// clamped there (Linux has undefined behaviour instead).
#[must_use]
pub const fn time64_to_tm(time: i64) -> BrokenDown {
    // "we convert it to seconds since 0000-03-01 and then assume it will
    // be non-negative."
    let shifted = time.saturating_add(719_468 * 86_400);
    let shifted = if shifted < 0 { 0 } else { shifted };
    let udays64 = shifted / 86_400;
    // `shifted` is clamped non-negative above.
    let secs = (shifted % 86_400).cast_unsigned() as u32;
    let udays = if udays64 > MAX_UDAYS as i64 {
        MAX_UDAYS
    } else {
        udays64.cast_unsigned() as u32
    };
    let mut bd = date_from_days(udays);
    let (hour, min, sec) = split_day_seconds(secs);
    bd.time.hour = hour;
    bd.time.min = min;
    bd.time.sec = sec;
    bd
}

/// The largest day number [`date_from_days`] takes: "4 * udays + 3 ...
/// should fit into a 32 bit unsigned variable."
pub const MAX_UDAYS: u32 = 1_073_741_823;

/// The date half of [`time64_to_tm`]: day `udays` counted from
/// 0000-03-01 (so 1970-01-01 is 719 468) to a date at midnight, with
/// `wday` and `yday`. 32-bit arithmetic throughout; days above
/// [`MAX_UDAYS`] are clamped to it.
#[must_use]
pub const fn date_from_days(udays: u32) -> BrokenDown {
    let udays = if udays > MAX_UDAYS { MAX_UDAYS } else { udays };
    // "0000-03-01 was a Wednesday"
    let wday = ((udays + 3) % 7) as u8;

    let u32tmp = 4 * udays + 3;
    let century = u32tmp / 146_097;
    let day_of_century = u32tmp % 146_097 / 4;

    let u32tmp = 4 * day_of_century + 3;
    let u64tmp = 2_939_745u64 * u32tmp as u64;
    let year_of_century = (u64tmp >> 32) as u32;
    let mut day_of_year = (u64tmp as u32) / 2_939_745 / 4;

    let mut year = 100 * century + year_of_century;
    let is_leap = if year_of_century != 0 {
        year_of_century.is_multiple_of(4)
    } else {
        century.is_multiple_of(4)
    };

    let u32tmp = 2141 * day_of_year + 132_377;
    let mut month = u32tmp >> 16;
    let day = (u32tmp & 0xffff) / 2141;

    // "January 01 is the 306-th day of the year in the computational
    // calendar."
    let is_jan_or_feb = day_of_year >= 306;
    year += is_jan_or_feb as u32;
    if is_jan_or_feb {
        month -= 12;
    }
    let day = day + 1;
    day_of_year = if is_jan_or_feb {
        day_of_year - 306
    } else {
        day_of_year + 31 + 28 + is_leap as u32
    };

    BrokenDown {
        time: RtcTime {
            sec: 0,
            min: 0,
            hour: 0,
            mday: day as u8,
            mon: month as u8,
            year: (year.wrapping_sub(1900)) as u16,
        },
        wday,
        yday: (day_of_year + 1) as u16,
    }
}

/// The time-of-day half of [`time64_to_tm`]: seconds into the day
/// (below 86 400) to hours, minutes and seconds.
#[must_use]
pub const fn split_day_seconds(secs: u32) -> (u8, u8, u8) {
    let hour = secs / 3600;
    let rem = secs - hour * 3600;
    let min = rem / 60;
    let sec = rem - min * 60;
    (hour as u8, min as u8, sec as u8)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn epoch_and_known_dates() {
        let t = time64_to_tm(0);
        assert_eq!(t.time, RtcTime::civil(1970, 1, 1, 0, 0, 0));
        assert_eq!(t.wday, 4, "Thursday");
        assert_eq!(t.yday, 1);
        assert_eq!(RtcTime::civil(1970, 1, 1, 0, 0, 0).to_time64(), 0);
        // 2000-02-29 (leap), 2024-11-14 12:34:56.
        let feb29 = RtcTime::civil(2000, 2, 29, 23, 59, 59);
        assert!(feb29.is_valid());
        assert_eq!(RtcTime::from_time64(feb29.to_time64()), feb29);
        let t = RtcTime::civil(2024, 11, 14, 12, 34, 56);
        assert_eq!(t.to_time64(), 1_731_587_696);
        assert_eq!(time64_to_tm(1_731_587_696).time, t);
        assert_eq!(time64_to_tm(1_731_587_696).wday, 4);
        assert!(!RtcTime::civil(2023, 2, 29, 0, 0, 0).is_valid());
        assert!(!RtcTime::civil(1969, 12, 31, 0, 0, 0).is_valid());
        assert_eq!(month_days(1, 2000), 29);
        assert_eq!(month_days(1, 1900), 28);
        assert_eq!(month_days(12, 2000), 0);
        assert_eq!(year_days(1, 2, 2024), 60);
        assert_eq!(year_days(31, 11, 2023), 364);
        assert_eq!(t.full_year(), 2024);
        assert_eq!(t.month(), 11);
        // Clamp below the algorithm's origin instead of UB.
        let _ = time64_to_tm(i64::MIN);
        let _ = time64_to_tm(i64::MAX);
    }

    proptest! {
        #[test]
        fn roundtrip_through_time64(t in 0i64..(1i64 << 40)) {
            let tm = RtcTime::from_time64(t);
            prop_assert!(tm.is_valid());
            prop_assert_eq!(tm.to_time64(), t);
        }

        #[test]
        fn roundtrip_through_tm(y in 1970u16..2500, m in 1u8..=12, d in 1u8..=28, h in 0u8..24, mi in 0u8..60, s in 0u8..60) {
            let tm = RtcTime::civil(y, m, d, h, mi, s);
            prop_assert_eq!(RtcTime::from_time64(tm.to_time64()), tm);
        }

        /// Day of week advances by one per day and the year-day is consistent.
        #[test]
        fn wday_and_yday_consistent(days in 0i64..200_000) {
            let a = time64_to_tm(days * 86_400);
            let b = time64_to_tm((days + 1) * 86_400);
            prop_assert_eq!(b.wday, (a.wday + 1) % 7);
            prop_assert_eq!(a.yday, year_days(a.time.mday, a.time.mon, a.time.full_year()) + 1);
        }
    }
}
