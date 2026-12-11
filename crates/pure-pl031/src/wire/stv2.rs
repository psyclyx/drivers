//! The ST Microelectronics v2 date encoding: `RTC_DR`/`RTC_MR`/`RTC_LR`
//! hold a packed calendar word instead of a second counter, and
//! `RTC_YDR`/`RTC_YMR`/`RTC_YLR` the year in BCD (`pl031_stv2_tm_to_time`,
//! `pl031_stv2_time_to_tm`).

use pure_hw::bitfield;

use crate::error::Invalid;
use crate::wire::bcd::{bcd2bin, bin2bcd};
use crate::wire::time::DateTime;

bitfield! {
    /// The packed date word (`RTC_SEC_SHIFT` .. `RTC_MON_SHIFT`).
    pub struct Stv2(u32) {
        /// Second, 0..=59 (`RTC_SEC_MASK`).
        SEC: [0..6],
        /// Minute, 0..=59 (`RTC_MIN_MASK`).
        MIN: [6..12],
        /// Hour, 0..=23 (`RTC_HOUR_MASK`).
        HOUR: [12..17],
        /// Day of week, 1..=7, 1 = Sunday (`RTC_WDAY_MASK`).
        WDAY: [17..20],
        /// Day of month, 1..=31 (`RTC_MDAY_MASK`).
        MDAY: [20..25],
        /// Month, 1..=12 (`RTC_MON_MASK`).
        MON: [25..29],
    }
}

/// A date as the two ST v2 registers hold it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stv2Time {
    /// The packed word for `DR`/`MR`/`LR`.
    pub time: Stv2,
    /// The BCD year for `YDR`/`YMR`/`YLR`: century in bits 15:8, year in 7:0.
    pub bcd_year: u32,
}

/// The year as `pl031_stv2_tm_to_time` encodes it:
/// `bin2bcd(year % 100) | bin2bcd(year / 100) << 8`.
#[must_use]
pub const fn year_to_bcd(year: i32) -> u32 {
    let y = year.rem_euclid(10_000) as u32;
    bin2bcd((y % 100) as u8) as u32 | (bin2bcd((y / 100) as u8) as u32) << 8
}

/// The inverse (`pl031_stv2_time_to_tm`):
/// `bcd2bin(bcd_year) + bcd2bin(bcd_year >> 8) * 100`.
#[must_use]
pub const fn bcd_to_year(bcd_year: u32) -> i32 {
    bcd2bin(bcd_year as u8) as i32 + bcd2bin((bcd_year >> 8) as u8) as i32 * 100
}

impl Stv2Time {
    /// `pl031_stv2_tm_to_time`: encode `tm` with `wday` (0 = Sunday, 0..=6)
    /// or, when `None`, the weekday computed from the date ("wday masking
    /// is not working in hardware so wday must be valid").
    pub fn encode(tm: &DateTime, wday: Option<u8>) -> Result<Self, Invalid> {
        let wday = match wday {
            Some(w) if w > 6 => return Err(Invalid::Weekday(w)),
            Some(w) => w,
            None => DateTime::from_secs(tm.to_secs()).weekday(),
        };
        let time = Stv2(0)
            .with(Stv2::MON, u32::from(tm.month))
            .with(Stv2::MDAY, u32::from(tm.day))
            .with(Stv2::WDAY, u32::from(wday) + 1)
            .with(Stv2::HOUR, u32::from(tm.hour))
            .with(Stv2::MIN, u32::from(tm.min))
            .with(Stv2::SEC, u32::from(tm.sec));
        Ok(Self {
            time,
            bcd_year: year_to_bcd(tm.year),
        })
    }

    /// `pl031_stv2_time_to_tm`: the date held, and its weekday (0 = Sunday)
    /// as the register says it.
    #[must_use]
    pub fn decode(&self) -> (DateTime, u8) {
        let t = self.time;
        let tm = DateTime {
            year: bcd_to_year(self.bcd_year),
            month: t.get(Stv2::MON) as u8,
            day: t.get(Stv2::MDAY) as u8,
            hour: t.get(Stv2::HOUR) as u8,
            min: t.get(Stv2::MIN) as u8,
            sec: t.get(Stv2::SEC) as u8,
        };
        (tm, (t.get(Stv2::WDAY) as u8).wrapping_sub(1))
    }
}

/// The ST reset value `pl031_probe` corrects: `YDR == 0x2000` with month 2,
/// day 1, weekday 2 (`0x02120000`) is 2000-01-01 mislabelled; the fix
/// writes weekday 7 (Saturday) back.
pub mod reset_fix {
    /// `YDR` at reset.
    pub const YEAR: u32 = 0x2000;
    /// The `DR` bits compared (`RTC_MON_MASK | RTC_MDAY_MASK | RTC_WDAY_MASK`).
    pub const MASK: u32 = (0xf << 25) | (0x1f << 20) | (0x7 << 17);
    /// The erroneous reset date word, masked.
    pub const BROKEN: u32 = 0x0212_0000;
    /// The corrected weekday field.
    pub const FIXED_WDAY: u32 = 0x7 << 17;
    /// Does `dr` (with `YDR == YEAR`) carry the broken reset date?
    #[must_use]
    pub const fn needs_fix(ydr: u32, dr: u32) -> bool {
        ydr == YEAR && dr & MASK == BROKEN
    }
    /// The corrected word.
    #[must_use]
    pub const fn fixed(dr: u32) -> u32 {
        dr | FIXED_WDAY
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_encoding() {
        let tm = DateTime {
            year: 2026,
            month: 11,
            day: 14,
            hour: 3,
            min: 46,
            sec: 7,
        };
        let e = Stv2Time::encode(&tm, None).unwrap();
        assert_eq!(e.bcd_year, 0x2026);
        // 2026-11-14 is a Saturday (wday 6 -> field 7).
        assert_eq!(
            e.time.0,
            (11 << 25) | (14 << 20) | (7 << 17) | (3 << 12) | (46 << 6) | 7
        );
        let (back, wday) = e.decode();
        assert_eq!(back, tm);
        assert_eq!(wday, 6);
        assert_eq!(Stv2Time::encode(&tm, Some(7)), Err(Invalid::Weekday(7)));
        let e = Stv2Time::encode(&tm, Some(0)).unwrap();
        assert_eq!(e.decode().1, 0);
        assert_eq!(year_to_bcd(1999), 0x1999);
        assert_eq!(bcd_to_year(0x1999), 1999);
        assert_eq!(year_to_bcd(-1), 0x9999, "wraps into the 0..9999 range");
        assert!(reset_fix::needs_fix(0x2000, 0x0212_0000 | 5));
        assert!(!reset_fix::needs_fix(0x2001, 0x0212_0000));
        assert!(!reset_fix::needs_fix(0x2000, 0x0222_0000));
        assert_eq!(reset_fix::fixed(0x0212_0000) >> 17 & 7, 7);
    }

    proptest! {
        #[test]
        fn roundtrip(secs in -62_167_219_200i64..=253_402_300_799, wday in 0u8..7) {
            let tm = DateTime::from_secs(secs);
            let e = Stv2Time::encode(&tm, Some(wday)).unwrap();
            let (back, w) = e.decode();
            prop_assert_eq!(back, tm);
            prop_assert_eq!(w, wday);
            prop_assert_eq!(Stv2Time::encode(&tm, None).unwrap().decode().1, tm.weekday());
        }
    }
}
