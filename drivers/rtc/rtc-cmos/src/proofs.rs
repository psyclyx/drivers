//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-rtc-cmos`. Where the proptests sample, these
//! exhaust. The calendar and BCD proofs live with the code in `halos-rtc`
//! (`spec/rtc/src/proofs.rs`).

#![allow(dead_code)]

use rtc::{RtcTime, days_in_month};

use crate::ctrl::{IrqStatus, alarm_limit};
use crate::error::AlarmRange;
use crate::regs::{RTC_AF, RTC_AIE, RTC_IRQF, RTC_PF, RTC_PIE, RTC_UF, RTC_UIE};
use crate::wire::{
    AlarmKind, Encoding, decode_alarm_field, encode_alarm_field, hz_for_rate_select,
    rate_select_for_hz, year_from_registers, year_to_registers,
};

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
/// Linux accepts (`tm_year` 0..=255, at most 169 without a century), and
/// `get_time` recovers the year when a century register exists (and the
/// two low digits otherwise).
#[kani::proof]
fn year_roundtrip() {
    let y: i32 = kani::any();
    kani::assume(y > -100_000 && y < 100_000);
    let c: bool = kani::any();
    let bcd: bool = kani::any();
    let enc = Encoding { bcd, h24: true };
    let r = year_to_registers(y, c);
    let accepted = (1900..=2155).contains(&y) && (c || y <= 2069);
    assert_eq!(r.is_ok(), accepted);
    if let Ok((yrs, cen)) = r {
        assert!(yrs < 100);
        let back = year_from_registers(
            enc.encode(yrs),
            if c { Some(enc.encode(cen)) } else { None },
            enc,
        );
        if c {
            // 1900..=1969 reads back a century later (the <= 69 rule
            // after the century, which is 19 for those).
            if y <= 1969 {
                assert_eq!(back, y + 100);
            } else {
                assert_eq!(back, y);
            }
        } else {
            assert_eq!(back % 100, y % 100);
            assert!(back >= 1970 && back <= 2069);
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
        assert_eq!(decode_alarm_field(raw, kind, enc), Some(v));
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

/// `cmos_checkintr`'s masking, for every flags and control byte: an event
/// is reported exactly when its flag is set and its enable is on, and
/// `IRQF` passes through unmasked.
#[kani::proof]
fn irq_masking() {
    let flags: u8 = kani::any();
    let control: u8 = kani::any();
    let s = IrqStatus::masked(flags, control);
    assert_eq!(s.periodic, flags & RTC_PF != 0 && control & RTC_PIE != 0);
    assert_eq!(s.alarm, flags & RTC_AF != 0 && control & RTC_AIE != 0);
    assert_eq!(s.update, flags & RTC_UF != 0 && control & RTC_UIE != 0);
    assert_eq!(s.irqf, flags & RTC_IRQF != 0);
}

/// `cmos_validate_alarm`'s reach: one day exactly; one month is 28..=31
/// days and one year 365..=366 days (the target day clamped to the
/// month's last), for every valid time of 1970..2200. A proof for each.
#[kani::proof]
#[kani::solver(kissat)]
fn alarm_reaches_a_day() {
    assert_eq!(alarm_reach(AlarmRange::Day), DAY);
}

#[kani::proof]
#[kani::solver(kissat)]
fn alarm_reaches_a_month() {
    let m = alarm_reach(AlarmRange::Month);
    assert!(m >= 28 * DAY && m <= 31 * DAY);
}

#[kani::proof]
#[kani::solver(kissat)]
fn alarm_reaches_a_year() {
    let yr = alarm_reach(AlarmRange::Year);
    assert!(yr >= 365 * DAY && yr <= 366 * DAY);
}

const DAY: i64 = 86_400;

/// From any midnight to the first second out of reach.
fn alarm_reach(range: AlarmRange) -> i64 {
    let y: i32 = kani::any();
    let mo: u8 = kani::any();
    let d: u8 = kani::any();
    kani::assume(y >= 1970 && y < 2200 && mo >= 1 && mo <= 12);
    kani::assume(d >= 1 && d <= days_in_month(mo, y));
    let now = RtcTime::new(y, mo, d, 0, 0, 0);
    alarm_limit(&now, range) + 1 - now.to_secs()
}
