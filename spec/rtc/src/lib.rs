//! # halos-rtc
//!
//! What every real-time clock driver needs to say about time, as pure
//! functions: the proleptic Gregorian calendar of Linux
//! `drivers/rtc/lib.c` (`rtc_time64_to_tm`, `rtc_tm_to_time64`,
//! `rtc_month_days`, `rtc_year_days`, `rtc_valid_tm`) and the binary-coded
//! decimal of `include/linux/bcd.h`. No hardware, no waiting, no
//! dependencies: a firmware reading a CMOS dump, a BMC's SEL decoder, a
//! device model and a fuzzer use it as they are.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`time`] | [`RtcTime`] (a calendar date and time of day, human-numbered: full year, month 1..=12), seconds ↔ date, leap years, month and year days, weekday, the `RTC_TIMESTAMP_*` range ends |
//! | [`bcd`] | `bcd2bin`, `bin2bcd`, `bcd_is_valid` |
//!
//! [`RtcTime`] is not `struct rtc_time`: the year is the year (2024, not
//! 124) and January is month 1. A driver whose registers hold Linux's
//! offsets (the MC146818's two-digit year, a 0-based month) converts at
//! its register layer, where the offset is a hardware fact.
//!
//! ```
//! use rtc::RtcTime;
//!
//! let t = RtcTime::new(2000, 2, 29, 12, 34, 56);
//! assert!(t.is_valid());
//! assert_eq!(t.to_secs(), 951_827_696);
//! assert_eq!(RtcTime::from_secs(951_827_696), t);
//! assert_eq!(t.weekday(), 2); // Tuesday
//! assert_eq!(rtc::bcd::bin2bcd(59), 0x59);
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod bcd;
pub mod time;

#[cfg(kani)]
mod proofs;

pub use bcd::{bcd_is_valid, bcd2bin, bin2bcd};
pub use time::{
    RtcTime, SECS_PER_DAY, civil_from_days, days_from_civil, days_in_month, is_leap_year,
    split_secs, year_days,
};
