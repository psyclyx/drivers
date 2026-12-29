//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). The calendar and BCD
//! proofs live with the code in `halos-rtc` (`spec/rtc/src/proofs.rs`);
//! these cover the ST v2 packed word, its BCD year and the reset fix over
//! every value, and the range check every write goes through.

#![allow(dead_code)]

use rtc::RtcTime;

use crate::ctrl::in_range;
use crate::wire::stv2::{Stv2, Stv2Time, bcd_to_year, reset_fix, year_to_bcd};

/// The ST v2 word round-trips every date and weekday, and rejects exactly
/// the weekdays above 6.
#[kani::proof]
fn stv2_roundtrip() {
    let y: i32 = kani::any();
    let m: u8 = kani::any();
    let d: u8 = kani::any();
    let h: u8 = kani::any();
    let mi: u8 = kani::any();
    let s: u8 = kani::any();
    let w: u8 = kani::any();
    kani::assume(y >= 0 && y <= 9999 && m >= 1 && m <= 12 && d >= 1 && d <= 31);
    kani::assume(h < 24 && mi < 60 && s < 60);
    let tm = RtcTime::new(y, m, d, h, mi, s);
    let r = Stv2Time::encode(&tm, Some(w));
    assert_eq!(r.is_ok(), w <= 6);
    if let Ok(e) = r {
        let (back, wb) = e.decode();
        assert_eq!(back, tm);
        assert_eq!(wb, w);
        assert_eq!(e.time.get(Stv2::WDAY), u32::from(w) + 1);
    }
}

/// The BCD year word round-trips every year `0..=9999`.
#[kani::proof]
fn stv2_year_bcd() {
    let y: i32 = kani::any();
    kani::assume(y >= 0 && y <= 9999);
    let b = year_to_bcd(y);
    assert!(b <= 0x9999);
    assert_eq!(bcd_to_year(b), y);
}

/// The reset fix recognises exactly the broken pattern and always writes
/// a weekday field of 7.
#[kani::proof]
fn stv2_reset_fix() {
    let ydr: u32 = kani::any();
    let dr: u32 = kani::any();
    assert_eq!(
        reset_fix::needs_fix(ydr, dr),
        ydr == 0x2000 && dr & reset_fix::MASK == 0x0212_0000
    );
    assert_eq!(reset_fix::fixed(dr) & Stv2::WDAY.mask(), Stv2::WDAY.mask());
}

/// `rtc_valid_range`: a time passes exactly when it lies in the variant's
/// range, for every range and time.
#[kani::proof]
fn range_check() {
    let secs: i64 = kani::any();
    let min: i64 = kani::any();
    let max: i64 = kani::any();
    assert_eq!(in_range(secs, (min, max)), min <= secs && secs <= max);
}
