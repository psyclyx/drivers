//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-hpet`. Each harness states a property over
//! *all* inputs of the given width.

use crate::regs::{Id, TnCfg};
use crate::wire::{
    Capabilities, FsbRoute, HPET_MAX_PERIOD, HPET_MIN_CYCLES, HPET_MIN_PERIOD, HPET_MIN_PROG_DELTA,
    MAX_DELTA, MultShift, TimerCaps, cnt_ahead, frequency_hz, next_event_ok, ns_to_ticks,
    periodic_delta, ticks_to_ns,
};

/// The periods the value harnesses run at: Linux's two bounds, QEMU's
/// 10 ns and the ICH's 69.841279 ns. CBMC cannot bit-blast a 64- or
/// 128-bit division by a symbolic divisor in useful time, so the divisor
/// is one of these and everything else stays symbolic; division is
/// monotone in the divisor, so the bounds at the two ends hold between
/// them. The proptests in `wire/clock.rs` cover every period.
fn any_period() -> u32 {
    match kani::any::<u8>() % 4 {
        0 => HPET_MIN_PERIOD,
        1 => HPET_MAX_PERIOD,
        2 => 10_000_000,
        _ => 69_841_279,
    }
}

/// `frequency_hz` accepts exactly the Linux range (all of `u32`), and at
/// the range's ends the result is `10^15 / period` within `10^7..=10^10`.
#[kani::proof]
fn frequency_range() {
    let p: u32 = kani::any();
    assert_eq!(
        frequency_hz(p).is_ok(),
        (HPET_MIN_PERIOD..=HPET_MAX_PERIOD).contains(&p)
    );
    let p = any_period();
    let f = frequency_hz(p).unwrap();
    assert_eq!(f, 1_000_000_000_000_000 / u64::from(p));
    assert!(f >= 10_000_000);
    assert!(f <= 10_000_000_000);
}

/// Ticks → ns → ticks loses at most one tick plus the rounding of the
/// frequency for any tick count below 2^24 (the 128-bit arithmetic
/// does not finish in CBMC much wider; the proptests take any `u64`).
#[kani::proof]
fn ticks_ns_roundtrip() {
    let period = any_period();
    let ticks: u64 = kani::any();
    kani::assume(ticks < 1 << 24);
    let freq = frequency_hz(period).unwrap();
    let ns = ticks_to_ns(ticks, period);
    let back = ns_to_ticks(ns, freq);
    let slack = (u128::from(ticks) * u128::from(period) / 1_000_000_000_000_000) as u64 + 2;
    assert!(back <= ticks);
    assert!(ticks - back <= slack);
}

/// `cnt_ahead` is the signed 32-bit comparison, antisymmetric, and
/// `next_event_ok` is exactly "at least HPET_MIN_CYCLES ahead".
#[kani::proof]
fn counter_comparisons() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    assert_eq!(cnt_ahead(a, b), b.wrapping_sub(a).cast_signed() < 0);
    // Antisymmetric except exactly half the range apart, where both
    // signed differences are i32::MIN and each counter is "ahead".
    if a.wrapping_sub(b) == 0x8000_0000 {
        assert!(cnt_ahead(a, b) && cnt_ahead(b, a));
    } else {
        assert!(!(cnt_ahead(a, b) && cnt_ahead(b, a)));
    }
    let d = a.wrapping_sub(b).cast_signed();
    assert_eq!(next_event_ok(a, b), d >= HPET_MIN_CYCLES.cast_signed());
    if next_event_ok(a, b) {
        assert!(cnt_ahead(a, b));
    }
}

/// `periodic_delta` accepts exactly the clockevent bounds and returns
/// the tick count it validated.
#[kani::proof]
fn periodic_delta_bounds() {
    let period_ns: u64 = kani::any();
    // Up to 4.29 s: past MAX_DELTA at the fast end, past
    // HPET_MIN_PROG_DELTA everywhere; wider does not finish in CBMC.
    kani::assume(period_ns < 1 << 32);
    // The frequency of one of the representative periods (see `any_period`).
    let freq = frequency_hz(any_period()).unwrap();
    let ticks = ns_to_ticks(period_ns, freq);
    let r = periodic_delta(period_ns, freq);
    let ok = ticks >= u64::from(HPET_MIN_PROG_DELTA) && ticks <= u64::from(MAX_DELTA);
    assert_eq!(r.is_ok(), ok);
    if let Ok(d) = r {
        assert_eq!(u64::from(d), ticks);
    }
}

/// The FSB route word round-trips for every address and data.
#[kani::proof]
fn fsb_route_roundtrip() {
    let address: u32 = kani::any();
    let data: u32 = kani::any();
    let r = FsbRoute { address, data };
    assert_eq!(FsbRoute::decode(r.encode()), r);
    assert_eq!(r.dwords(), (data, address));
}

/// Capability decoding keeps every defined field and drops the reserved
/// ones; timer capability decoding reads the right bits.
#[kani::proof]
fn capabilities_decode() {
    let raw: u32 = kani::any();
    let period: u32 = kani::any();
    let c = Capabilities::decode(Id(raw), period);
    assert_eq!(c.revision, raw as u8);
    assert_eq!(u32::from(c.timers), ((raw >> 8) & 0x1f) + 1);
    assert_eq!(c.counter_64bit, raw & 0x2000 != 0);
    assert_eq!(c.legacy_routing, raw & 0x8000 != 0);
    assert_eq!(c.vendor, (raw >> 16) as u16);
    assert_eq!(c.period_fs, period);
    assert_eq!(
        c.encode_id().raw(),
        raw & (0xffff_0000 | 0x8000 | 0x2000 | 0x1f00 | 0xff)
    );
    let tcfg: u32 = kani::any();
    let route_cap: u32 = kani::any();
    let t = TimerCaps::decode(TnCfg(tcfg), route_cap);
    assert_eq!(t.periodic, tcfg & 0x10 != 0);
    assert_eq!(t.bits64, tcfg & 0x20 != 0);
    assert_eq!(t.fsb, tcfg & 0x8000 != 0);
    assert_eq!(u32::from(t.boot_route), (tcfg >> 9) & 0x1f);
    let pin: u8 = kani::any();
    assert_eq!(
        t.can_route(pin),
        pin < 32 && route_cap & (1u32 << (pin & 31)) != 0
    );
}

/// `clocks_calc_mult_shift` for the QEMU and ICH frequencies over a
/// range of `maxsec`: `maxsec` seconds of cycles never overflow 64 bits
/// through `mult`, and one second converts to a second within 0.1 %.
#[kani::proof]
#[kani::unwind(40)]
fn mult_shift_fits() {
    let which: bool = kani::any();
    let from: u32 = if which { 100_000_000 } else { 14_318_179 };
    let maxsec: u32 = kani::any();
    kani::assume(maxsec >= 1 && maxsec <= 4096);
    let ms = MultShift::calc(from, 1_000_000_000, maxsec);
    assert!(ms.shift <= 32);
    let cycles = u64::from(from) * u64::from(maxsec);
    assert!((cycles as u128) * u128::from(ms.mult) < (1u128 << 64));
    let ns = ms.cyc2ns(u64::from(from));
    let err = (ns as i128 - 1_000_000_000i128).abs();
    assert!(err < 1_000_000);
}
