//! Pure encodings: the ST v2 packed date word. The calendar arithmetic
//! Linux's RTC core does for every RTC driver (`drivers/rtc/lib.c`) and
//! binary-coded decimal (`bcd.h`) are `halos-rtc`'s ([`rtc::time`],
//! [`rtc::bcd`]). Usable without the driver.

pub mod stv2;

pub use stv2::{Stv2, Stv2Time, bcd_to_year, year_to_bcd};
