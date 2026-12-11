//! Pure encodings: the calendar arithmetic Linux's RTC core does for every
//! RTC driver (`drivers/rtc/lib.c`), binary-coded decimal (`bcd.h`), and
//! the ST v2 packed date word. Usable without the driver.

pub mod bcd;
pub mod stv2;
pub mod time;

pub use bcd::{bcd2bin, bin2bcd};
pub use stv2::{Stv2, Stv2Time, bcd_to_year, year_to_bcd};
pub use time::{
    DateTime, civil_from_days, days_from_civil, days_in_month, is_leap_year, year_days,
};
