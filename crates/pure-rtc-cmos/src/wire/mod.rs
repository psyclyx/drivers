//! The pure codecs: what the register bytes mean.
//!
//! Usable without the rest of the driver (a firmware reading a CMOS dump,
//! a model, a fuzzer). Nothing here touches hardware or waits.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`bcd`] | `bcd2bin`, `bin2bcd`, `bcd_is_valid` (`include/linux/bcd.h`) |
//! | [`time`] | `RtcTime` (`struct rtc_time`), `mktime64`, `rtc_time64_to_tm`, `rtc_valid_tm`, `rtc_month_days` |
//! | [`fields`] | BCD/binary and 12/24-hour encodings, the year/century split, alarm wildcards, the periodic rate table |

pub mod bcd;
pub mod fields;
pub mod time;

pub use bcd::{bcd_is_valid, bcd2bin, bin2bcd};
pub use fields::{
    AlarmField, AlarmKind, AlarmTime, Encoding, decode_alarm_field, encode_alarm_field,
    hz_for_rate_select, rate_select_for_hz, year_from_registers, year_to_registers,
};
pub use time::{
    BrokenDown, MAX_UDAYS, RtcTime, date_from_days, is_leap_year, mktime64, month_days,
    split_day_seconds, time64_to_tm, year_days,
};
