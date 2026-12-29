//! Kani bounded proofs for the calendar and BCD.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-rtc`. Where the proptests sample, these
//! exhaust: the civil-day conversions over every day of
//! `RTC_TIMESTAMP_BEGIN_0000..=RTC_TIMESTAMP_END_9999` and beyond, BCD
//! over every byte.

#![allow(dead_code)]

use crate::bcd::{bcd_is_valid, bcd2bin, bin2bcd};
use crate::time::{
    RtcTime, civil_from_days, days_from_civil, days_in_month, is_leap_year, split_secs, year_days,
};

/// `bin2bcd` then `bcd2bin` is the identity below 100 and produces valid
/// BCD; `bcd2bin` of every valid BCD byte is below 100 and round-trips;
/// no byte decodes above 165.
#[kani::proof]
fn bcd_roundtrip() {
    let v: u8 = kani::any();
    kani::assume(v < 100);
    let b = bin2bcd(v);
    assert!(bcd_is_valid(b));
    assert_eq!(bcd2bin(b), v);
    let x: u8 = kani::any();
    if bcd_is_valid(x) {
        assert!(bcd2bin(x) < 100);
        assert_eq!(bin2bcd(bcd2bin(x)), x);
    }
    assert!(bcd2bin(x) <= 165);
}

/// `civil_from_days` yields a valid date and `days_from_civil` inverts
/// it, for every day from before year 0 to after 9999 (the widest range
/// any RTC represents: `RTC_TIMESTAMP_BEGIN_0000..END_9999`).
#[kani::proof]
#[kani::solver(kissat)]
fn civil_days_roundtrip() {
    let z: i64 = kani::any();
    kani::assume(z > -800_000 && z < 3_000_000);
    let (y, m, d) = civil_from_days(z);
    assert!((1..=12).contains(&m));
    assert!(d >= 1 && d <= days_in_month(m, y));
    assert_eq!(days_from_civil(y, m, d), z);
}

/// Every valid civil date maps to a day count that maps back to it.
#[kani::proof]
#[kani::solver(kissat)]
fn days_civil_roundtrip() {
    let y: i32 = kani::any();
    let m: u8 = kani::any();
    let d: u8 = kani::any();
    kani::assume(y >= -1000 && y <= 10_000);
    kani::assume(m >= 1 && m <= 12);
    kani::assume(d >= 1 && d <= days_in_month(m, y));
    let z = days_from_civil(y, m, d);
    assert_eq!(civil_from_days(z), (y, m, d));
}

/// The time-of-day half of `split_secs`, the part of
/// `RtcTime::from_secs` before the calendar: every second of a day splits
/// into an in-range hour, minute and second that recombine to it.
///
/// The day half (`secs.div_euclid(86400)` over the RTC range lands in
/// [`civil_days_roundtrip`]'s range) is a unit test at the range ends
/// (`time::tests::split_secs_covers_the_rtc_range`; floored division is
/// monotonic): CBMC does not settle the 64-bit signed division in
/// reasonable time. Together: `from_secs` is `civil_from_days` of that
/// day plus this time of day and `to_secs` recombines with
/// `days_from_civil(..) * 86400`, so `to_secs(from_secs(s)) == s`.
#[kani::proof]
fn time_of_day_split() {
    let secs: i64 = kani::any();
    let rem: u32 = kani::any();
    kani::assume(rem < 86_400);
    kani::assume(secs >= 0 && secs < 86_400 && secs == i64::from(rem));
    let (days, h, m, s) = split_secs(secs);
    assert_eq!(days, 0);
    assert!(h < 24 && m < 60 && s < 60);
    assert_eq!(u32::from(h) * 3600 + u32::from(m) * 60 + u32::from(s), rem);
}

/// `year_days` is strictly increasing within a year and ends at 364/365.
#[kani::proof]
fn year_days_bounds() {
    let y: i32 = kani::any();
    let m: u8 = kani::any();
    let d: u8 = kani::any();
    kani::assume(y >= 0 && y <= 9999);
    kani::assume(m >= 1 && m <= 12);
    kani::assume(d >= 1 && d <= days_in_month(m, y));
    let yd = year_days(d, m, y);
    assert!(yd <= 364 + u16::from(is_leap_year(y)));
    if d < days_in_month(m, y) {
        assert_eq!(year_days(d + 1, m, y), yd + 1);
    } else if m < 12 {
        assert_eq!(year_days(1, m + 1, y), yd + 1);
    } else {
        assert_eq!(yd, 364 + u16::from(is_leap_year(y)));
    }
}

/// `days_in_month` agrees with the Gregorian leap rule for every month
/// of every year in 0..10 000, and is 0 exactly off the month range.
#[kani::proof]
fn month_days_leap_rule() {
    let m: u8 = kani::any();
    let y: i32 = kani::any();
    kani::assume(y >= 0 && y < 10_000);
    let d = days_in_month(m, y);
    if m == 0 || m > 12 {
        assert_eq!(d, 0);
    } else {
        assert!(d >= 28 && d <= 31);
        if m == 2 {
            let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
            assert_eq!(d, if leap { 29 } else { 28 });
        }
    }
}

/// `RtcTime::is_valid` is exactly: a real month, a day that month has, an
/// in-range time of day.
#[kani::proof]
fn validity_rule() {
    let y: i32 = kani::any();
    let mo: u8 = kani::any();
    let d: u8 = kani::any();
    let h: u8 = kani::any();
    let mi: u8 = kani::any();
    let s: u8 = kani::any();
    kani::assume(y >= 0 && y < 10_000);
    let t = RtcTime::new(y, mo, d, h, mi, s);
    let real_day = (1..=12).contains(&mo) && d >= 1 && d <= days_in_month(mo, y);
    assert_eq!(t.is_valid(), real_day && h < 24 && mi < 60 && s < 60);
}
