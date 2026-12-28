//! Limits, setpoints and decoders over every input.
use crate::{
    Notifications, Offer, Output, Protection, Telemetry, Trip, VoocStatus,
    events::code,
    protect::NO_SENSOR,
    wire::{Frame, HEADER, Header, word},
};

fn limits() -> Protection {
    let p = Protection {
        max_uv: kani::any(),
        max_ua: kani::any(),
        min_temperature: kani::any(),
        max_temperature: kani::any(),
    };
    kani::assume(p.validate().is_ok());
    p
}
#[kani::proof]
fn a_passing_reading_is_inside_every_limit() {
    let p = limits();
    let t = Telemetry {
        uv: kani::any(),
        ua: kani::any(),
        temperature: kani::any(),
    };
    match p.check(t) {
        Ok(()) => {
            assert!(t.uv != 0 && t.uv <= p.max_uv);
            assert!(t.ua.unsigned_abs() <= p.max_ua);
            assert!(t.temperature >= p.min_temperature && t.temperature <= p.max_temperature);
        }
        Err(trip) => {
            assert!(!matches!(trip, Trip::Hot) || t.temperature > p.max_temperature);
            assert!(!matches!(trip, Trip::Cold) || t.temperature < p.min_temperature);
        }
    }
}
#[kani::proof]
fn a_lost_sensor_always_stops() {
    let t = Telemetry {
        uv: kani::any(),
        ua: kani::any(),
        temperature: kani::any(),
    };
    kani::assume(t.uv == 0 || t.temperature <= NO_SENSOR);
    assert_eq!(limits().check(t), Err(Trip::Telemetry));
}
#[kani::proof]
fn ufcs_offers_are_ordered_and_bound_setpoints() {
    if let Some(o) = Offer::ufcs(kani::any()) {
        assert!(o.min_mv != 0 && o.min_mv <= o.max_mv && o.min_ma <= o.max_ma);
        assert!(matches!(o.step_mv, 10 | 20) && o.step_ma >= 10 && o.step_ma <= 80);
        assert!(!o.allows(o.max_mv + 1, o.max_ma));
        assert!(!o.allows(o.max_mv, o.max_ma + 1));
        assert!(!o.allows(o.min_mv, 0));
    }
}
#[kani::proof]
fn source_words_never_report_a_dead_output() {
    if let Some(o) = Output::ufcs(kani::any()) {
        assert!(o.mv != 0);
        assert!(o.temperature.is_none_or(|t| t > -50 && t <= 205));
    }
    if let Some(o) = Output::pps(kani::any()) {
        assert!(o.mv != 0 && o.mv <= 0xfffe * 20 && o.ma <= 0xfe * 50);
    }
}
#[kani::proof]
fn protection_events_end_vooc() {
    let s = VoocStatus(kani::any());
    let n = s.0 as u8;
    if matches!(n, 5 | 6 | 7 | 9 | 10 | 12..=17) || n > 17 {
        assert!(!s.may_continue());
    }
    if n == 4 && matches!(s.0 >> 16 & 0xff, 7 | 16) {
        assert!(!s.may_continue());
    }
}
#[kani::proof]
fn latched_notifications_are_independent() {
    let mut set = Notifications::new();
    let (a, b): (u8, u8) = (kani::any(), kani::any());
    set.insert(a);
    set.insert(b);
    let pair =
        (a == code::OTG_ON && b == code::OTG_OFF) || (a == code::OTG_OFF && b == code::OTG_ON);
    assert!(set.contains(b));
    assert_eq!(set.contains(a), !pair);
    assert!(set.take(b));
    assert!(!set.contains(b));
}
#[kani::proof]
#[kani::unwind(26)]
fn frames_round_trip() {
    let h = Header {
        owner: kani::any(),
        kind: kani::any(),
        opcode: kani::any(),
    };
    let v: [u32; 3] = kani::any();
    let f = Frame::<{ HEADER + 12 }>::words(h, &v);
    let (head, body) = Header::parse(f.bytes()).unwrap();
    assert_eq!(head, h);
    assert_eq!([word(body, 0), word(body, 1), word(body, 2)], v.map(Some));
    assert_eq!(word(body, 3), None);
    assert_eq!(word(body, usize::MAX), None);
}
