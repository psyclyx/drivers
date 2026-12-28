//! Protection, limit and packet invariants.
use crate::{Events, Limits, Message, Profile, Sample};

#[kani::proof]
fn accepted_measurements_are_inside_every_limit() {
    let l = Limits {
        output_mv: kani::any(),
        rectifier_mv: kani::any(),
        output_ma: kani::any(),
        junction: kani::any(),
    };
    let s = Sample::decode(kani::any());
    let powered = kani::any();
    if l.validate().is_ok() && l.check(s, powered).is_ok() {
        assert!(s.output_mv <= l.output_mv && s.output_mv < u16::MAX);
        assert!(s.rectifier_mv <= l.rectifier_mv && s.rectifier_mv < u16::MAX);
        assert!(s.output_ma <= l.output_ma && s.output_ma < u16::MAX);
        assert!(s.junction <= l.junction && s.junction < u16::MAX);
        assert!(!powered || (s.output_mv > 0 && s.rectifier_mv > 0));
    }
}
#[kani::proof]
fn every_protection_bit_is_a_fault_and_no_status_bit_is() {
    let e = Events(kani::any());
    let bit = |n: u32| e.0 & (1 << n) != 0;
    let rx = bit(0)
        || bit(2)
        || bit(3)
        || bit(4)
        || bit(5)
        || bit(6)
        || bit(14)
        || bit(15)
        || bit(17)
        || bit(18)
        || bit(20);
    assert_eq!(e.faults(false) != 0, rx);
    assert_eq!(e.faults(true) != 0, bit(1) || e.0 >> 24 != 0);
}
#[kani::proof]
fn power_class_never_exceeds_a_reported_capability() {
    let p = Profile::decode(kani::any());
    let class = p.class_mw(kani::any());
    assert!(matches!(class, 5000 | 10_000 | 11_000 | 15_000));
    if p.capability_mw >= 5000 {
        assert!(class <= p.capability_mw);
    }
}
#[kani::proof]
fn packets_fit_the_buffer() {
    let m = match kani::any::<u8>() & 3 {
        0 => Message::Query(kani::any()),
        1 => Message::Identity(kani::any()),
        2 => Message::Command(kani::any(), kani::any()),
        _ => Message::Match(kani::any()),
    };
    let (d, n) = m.encode();
    assert!(n <= d.len());
    if let Message::Query(c) = m {
        assert_eq!(d[1] ^ d[2], 0xff);
        assert_eq!(d[1], c);
    }
}
