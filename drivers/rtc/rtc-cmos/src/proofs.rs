//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-rtc-cmos`. Where the proptests sample, these
//! exhaust.

#![allow(dead_code)]

use crate::wire::{
    AlarmKind, Encoding, RtcTime, bcd_is_valid, bcd2bin, bin2bcd, date_from_days,
    decode_alarm_field, encode_alarm_field, hz_for_rate_select, month_days, rate_select_for_hz,
    split_day_seconds, year_days, year_from_registers, year_to_registers,
};

/// `bin2bcd` then `bcd2bin` is the identity below 100, produces valid
/// BCD, and `bcd2bin` of every valid BCD byte is below 100 and
/// round-trips.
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

/// Hours round-trip through every encoding for every hour of the day, and
/// the 12-hour form carries PM in bit 7.
#[kani::proof]
fn hours_roundtrip() {
    let h: u8 = kani::any();
    kani::assume(h < 24);
    let bcd: bool = kani::any();
    let h24: bool = kani::any();
    let enc = Encoding { bcd, h24 };
    let raw = enc.encode_hours(h);
    assert_eq!(enc.decode_hours(raw), h);
    if !h24 {
        assert_eq!(raw & 0x80 != 0, h >= 12);
        let digits = enc.decode(raw & 0x7f);
        assert!(digits >= 1 && digits <= 12);
    }
}

/// The year split for `set_time` is accepted exactly for the years
/// Linux accepts, and `get_time` recovers the year when a century
/// register exists (and the two low digits otherwise).
#[kani::proof]
fn year_roundtrip() {
    let y: u16 = kani::any();
    let c: bool = kani::any();
    let bcd: bool = kani::any();
    let enc = Encoding { bcd, h24: true };
    let r = year_to_registers(y, c);
    let accepted = y <= 255 && (c || y <= 169);
    assert_eq!(r.is_ok(), accepted);
    if let Ok((yrs, cen)) = r {
        assert!(yrs < 100);
        let back = year_from_registers(
            enc.encode(yrs),
            if c { Some(enc.encode(cen)) } else { None },
            enc,
        );
        if c {
            // tm_year 0..=69 reads back as 100..=169 (the <= 69 rule
            // after the century, which is 19 for those).
            if y <= 69 {
                assert_eq!(back, y + 100);
            } else {
                assert_eq!(back, y);
            }
        } else {
            assert_eq!(back % 100, y % 100);
            assert!(back >= 70 && back <= 169);
        }
    }
}

/// Alarm fields round-trip for every in-range value in both encodings,
/// and out-of-range values encode to "don't care" in BCD.
#[kani::proof]
fn alarm_field_roundtrip() {
    let v: u8 = kani::any();
    let bcd: bool = kani::any();
    let enc = Encoding { bcd, h24: true };
    let which: u8 = kani::any();
    kani::assume(which < 5);
    let (kind, ok) = match which {
        0 => (AlarmKind::Sec, v < 60),
        1 => (AlarmKind::Min, v < 60),
        2 => (AlarmKind::Hour, v < 24),
        3 => (AlarmKind::Mday, v >= 1 && v <= 31),
        _ => (AlarmKind::Mon, v >= 1 && v <= 12),
    };
    let raw = encode_alarm_field(v, kind, enc);
    if ok {
        let want = if matches!(kind, AlarmKind::Mon) {
            v - 1
        } else {
            v
        };
        assert_eq!(decode_alarm_field(raw, kind, enc), Some(want));
    } else if bcd {
        // `p.mon = (p.mon <= 12) ? bin2bcd(p.mon) : 0xff`: a month of 0
        // encodes as 0, which reads back as "don't care" like 0xff.
        if matches!(kind, AlarmKind::Mon) && v == 0 {
            assert_eq!(raw, 0);
        } else {
            assert_eq!(raw, 0xff);
        }
        assert_eq!(decode_alarm_field(raw, kind, enc), None);
    }
}

/// The rate table: every code 3..=15 maps to a power of two in 2..=8192
/// Hz and back; codes 1 and 2 are the aliases; every other rate is
/// rejected.
#[kani::proof]
fn rate_table() {
    let rs: u8 = kani::any();
    match hz_for_rate_select(rs) {
        Some(hz) => {
            assert!(hz.is_power_of_two() && hz >= 2 && hz <= 8192);
            if rs >= 3 {
                assert_eq!(rate_select_for_hz(hz), Some(rs));
            } else {
                assert_eq!(rate_select_for_hz(hz), Some(rs + 7));
            }
        }
        None => assert!(rs == 0 || rs > 15),
    }
    let hz: u32 = kani::any();
    if let Some(rs) = rate_select_for_hz(hz) {
        assert!(rs >= 3 && rs <= 15);
        assert_eq!(hz_for_rate_select(rs), Some(hz));
    } else {
        assert!(!hz.is_power_of_two() || hz < 2 || hz > 8192);
    }
}

/// The date half of `rtc_time64_to_tm` (Neri–Schneider over 32-bit day
/// numbers): every day from 1970-01-01 for 2^17 days (to 2328) maps to a
/// valid date whose `mktime64` at midnight is that day, with a weekday
/// and a day of the year that agree with `rtc_year_days`.
#[kani::proof]
fn date_from_days_roundtrip() {
    const EPOCH: u32 = 719_468;
    let d: u32 = kani::any();
    kani::assume(d >= EPOCH && d < EPOCH + (1 << 17));
    let bd = date_from_days(d);
    let t = bd.time;
    assert!(t.is_valid());
    assert_eq!(t.to_time64(), i64::from(d - EPOCH) * 86_400);
    assert!(bd.wday < 7);
    // 1970-01-01 was a Thursday.
    assert_eq!(u32::from(bd.wday), (d - EPOCH + 4) % 7);
    assert_eq!(bd.yday, year_days(t.mday, t.mon, t.full_year()) + 1);
}

/// The time-of-day half: every second of a day splits into a valid
/// hour, minute and second that recombine to it.
#[kani::proof]
fn day_seconds_split() {
    let s: u32 = kani::any();
    kani::assume(s < 86_400);
    let (h, m, sec) = split_day_seconds(s);
    assert!(h < 24 && m < 60 && sec < 60);
    assert_eq!(u32::from(h) * 3600 + u32::from(m) * 60 + u32::from(sec), s);
}

/// `rtc_month_days` agrees with the Gregorian leap rule for every month
/// of every year below 10 000.
#[kani::proof]
fn month_days_leap_rule() {
    let m: u8 = kani::any();
    let y: u32 = kani::any();
    kani::assume(y < 10_000);
    let d = month_days(m, y);
    if m >= 12 {
        assert_eq!(d, 0);
    } else {
        assert!(d >= 28 && d <= 31);
        if m == 1 {
            let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
            assert_eq!(d, if leap { 29 } else { 28 });
        }
    }
}

/// `RtcTime::civil` and the validity rule agree: a civil date with a real
/// day is valid from 1970 on, and the `tm_mon`/`tm_year` offsets are what
/// `struct rtc_time` uses.
#[kani::proof]
fn civil_and_validity() {
    let y: u16 = kani::any();
    let mo: u8 = kani::any();
    let d: u8 = kani::any();
    let h: u8 = kani::any();
    let mi: u8 = kani::any();
    let s: u8 = kani::any();
    kani::assume(y >= 1900 && y < 2200 && mo >= 1 && mo <= 12);
    let t = RtcTime::civil(y, mo, d, h, mi, s);
    assert_eq!(t.full_year(), u32::from(y));
    assert_eq!(t.month(), mo);
    assert_eq!(t.mon, mo - 1);
    let real_day = d >= 1 && d <= month_days(mo - 1, u32::from(y));
    assert_eq!(
        t.is_valid(),
        y >= 1970 && real_day && h < 24 && mi < 60 && s < 60
    );
}
