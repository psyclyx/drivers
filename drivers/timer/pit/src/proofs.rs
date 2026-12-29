//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-pit`. Each harness states a property over
//! *all* inputs of the given width.

use crate::regs::{ControlWord, PIT_TICK_RATE, ReadBack, Status};
use crate::wire::calibrate::{
    MAX_QUICK_PIT_ITERATIONS, latch_for_ms, quick_pit_converged, quick_pit_hopeless, quick_pit_khz,
};
use crate::wire::clock::{ClocksourceState, MAX_HZ, MIN_HZ, latch_for_hz};
use crate::wire::ctl::{Access, Channel, Control, Mode, ReadBackCmd, StatusInfo, latch_command};

/// Every non-read-back control word decodes and re-encodes to itself up
/// to the mode aliases (`110` → `010`, `111` → `011`); every read-back
/// word decodes and re-encodes to itself with bit 0 cleared; the status
/// byte round-trips the same way.
#[kani::proof]
fn control_words_roundtrip() {
    let raw: u8 = kani::any();
    let canon = if (raw >> 1) & 7 >= 6 {
        raw & !0x08
    } else {
        raw
    };
    match Control::decode(ControlWord(raw)) {
        None => assert_eq!(raw >> 6, 3),
        Some(c) => {
            assert_eq!(c.encode().0, canon);
            assert_eq!(c.channel.index(), raw >> 6);
            assert_eq!(c.access as u8, (raw >> 4) & 3);
            assert_eq!(c.bcd, raw & 1 != 0);
            assert_eq!(
                c.mode.is_periodic(),
                matches!(c.mode, Mode::RateGenerator | Mode::SquareWave)
            );
        }
    }
    match ReadBackCmd::decode(ReadBack(raw)) {
        None => assert_ne!(raw >> 6, 3),
        Some(rb) => {
            assert_eq!(rb.encode().0, raw & 0xfe);
            assert_eq!(rb.channels, (raw >> 1) & 7);
        }
    }
    let s = StatusInfo::decode(Status(raw));
    assert_eq!(s.encode().0, canon);
    assert_eq!(s.out, raw & 0x80 != 0);
    assert_eq!(s.null_count, raw & 0x40 != 0);
}

/// Channel indices, latch commands and the fixed Linux words.
#[kani::proof]
fn channels_and_fixed_words() {
    let n: u8 = kani::any();
    match Channel::from_index(n) {
        Ok(c) => {
            assert!(n < 3);
            assert_eq!(c.index(), n);
            assert_eq!(c.offset(), n as usize);
            assert_eq!(latch_command(c).0, n << 6);
            let s = ReadBackCmd::status_of(c);
            assert_eq!(s.encode().0, 0xe0 | (1 << (n + 1)));
        }
        Err(_) => assert!(n >= 3),
    }
    assert_eq!(Control::PERIODIC_CH0.encode().0, 0x34);
    assert_eq!(Control::ONESHOT_CH0.encode().0, 0x38);
    assert_eq!(Control::SHUTDOWN_CH0.encode().0, 0x30);
    assert_eq!(Control::CALIBRATE_CH2.encode().0, 0xb0);
    let b: u8 = kani::any();
    assert_eq!(Access::from_bits(b) as u8, b & 3);
    assert_eq!(
        Access::from_bits(b).bytes(),
        [0u8, 1, 1, 2][(b & 3) as usize]
    );
}

/// `latch_for_hz` rejects every rate outside `MIN_HZ..=MAX_HZ` (where
/// Linux's `(PIT_TICK_RATE + HZ/2) / HZ` is 0 or above 16 bits) and accepts
/// every rate inside with a latch of at least 1. The rounding inside the
/// domain (22 bits of input) is checked exhaustively by the unit test
/// `wire::clock::tests::latch_for_hz_exhaustive`; together they cover
/// every `u32`. The out-of-domain claim is checked here against Linux's
/// formula at the two boundaries, which is all a monotone quotient needs.
#[kani::proof]
fn latch_for_hz_domain() {
    let hz: u32 = kani::any();
    let r = latch_for_hz(hz);
    assert_eq!(r.is_ok(), (MIN_HZ..=MAX_HZ).contains(&hz));
    if let Err(e) = r {
        assert_eq!(e, crate::error::Invalid::Frequency(hz));
    }
    // Linux's quotient is above 16 bits at MIN_HZ - 1 and zero at MAX_HZ + 1,
    // and in range at both ends of the domain.
    let linux = |hz: u32| (PIT_TICK_RATE + hz / 2) / hz;
    assert!(linux(MIN_HZ - 1) > 0xffff);
    assert!(linux(MIN_HZ) <= 0xffff);
    assert_eq!(linux(MAX_HZ), 1);
    assert_eq!(linux(MAX_HZ + 1), 0);
}

/// `i8253_read`'s rule, from any prior state (a count below the latch, any
/// jiffy): the count it uses is at most `latch` (so the value is at least
/// `jifs * latch - 1`), below `latch` (so the value is inside
/// `[jifs*latch, (jifs+1)*latch)`) whenever the jiffy did not change, and
/// never above the previous count within one jiffy (so the value never
/// moves backwards). `relatch` is exactly `count > latch`.
#[kani::proof]
fn clocksource_rule_stays_in_the_jiffy() {
    let latch: u16 = kani::any();
    kani::assume(latch >= 1);
    let old_count: u16 = kani::any();
    kani::assume(old_count < latch);
    let old_jifs: u32 = kani::any();
    let mut s = ClocksourceState::new();
    let (prev, _) = s.rule(old_count, old_jifs, latch);
    let count: u16 = kani::any();
    let jifs: u32 = kani::any();
    let (c, relatch) = s.rule(count, jifs, latch);
    assert_eq!(relatch, count > latch);
    assert!(c <= latch);
    if jifs == old_jifs {
        assert!(c < latch);
        assert!(c <= prev);
    }
}

/// The value formula on top of the rule: in the jiffy for every count
/// below the latch, one below it for a count equal to the latch, never
/// panicking (16-bit jiffies keep the multiplication small for the solver;
/// the formula is linear in `jifs`).
#[kani::proof]
fn clocksource_value_formula() {
    let latch: u16 = kani::any();
    let jifs: u16 = kani::any();
    let count: u16 = kani::any();
    kani::assume(latch >= 1 && count <= latch);
    let mut s = ClocksourceState::new();
    let base = u64::from(jifs) * u64::from(latch);
    let v = s.read(count, u32::from(jifs), latch).value;
    if count < latch {
        assert!(v >= base && v < base + u64::from(latch));
    } else if jifs > 0 {
        assert_eq!(v + 1, base);
    }
}

/// `latch_for_ms` is `PIT_TICK_RATE * ms / 1000` when that fits 16 bits
/// and is not zero, for every `ms` up to a second.
#[kani::proof]
fn latch_for_ms_exact() {
    let ms: u32 = kani::any();
    kani::assume(ms <= 1000);
    let l = latch_for_ms(ms);
    let count = u64::from(PIT_TICK_RATE) * u64::from(ms) / 1000;
    assert_eq!(l.is_some(), count >= 1 && count <= 0xffff);
    if let Some(l) = l {
        assert_eq!(u64::from(l), count);
    }
}

/// `quick_pit_khz` is total (no overflow, no division by zero for any
/// `delta`), `None` exactly for `i == 0`; the 500 ppm tests do not
/// overflow for TSC deltas below 2^52 (about 52 days at 1 GHz, against a
/// 50 ms calibration window).
#[kani::proof]
fn calibration_arithmetic_total() {
    let i: u32 = kani::any();
    kani::assume(i <= MAX_QUICK_PIT_ITERATIONS);
    let delta: u64 = kani::any();
    assert_eq!(quick_pit_khz(delta, i).is_none(), i == 0);
    let d1: u64 = kani::any();
    let d2: u64 = kani::any();
    kani::assume(d1 < 1 << 52 && d2 < 1 << 52 && delta < 1 << 52);
    let _ = quick_pit_hopeless(d1, d2, delta);
    let _ = quick_pit_converged(d1, d2, delta);
}
