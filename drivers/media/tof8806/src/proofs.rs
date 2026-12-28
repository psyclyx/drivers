//! Records, command layout and clock correction.
use crate::{Calibration, ClockRatio, Measure, StateData, Thresholds, wire};

#[kani::proof]
fn records_need_identifier_two() {
    let raw: [u8; wire::CALIBRATION_BYTES] = kani::any();
    match Calibration::from_bytes(raw) {
        Ok(c) => {
            assert_eq!(c.bytes()[0] & 0x0f, 2);
            assert!(c.crosstalk() < 1 << 20);
        }
        Err(_) => assert!(raw[0] & 0x0f != 2),
    }
    let raw: [u8; wire::STATE_BYTES] = kani::any();
    assert_eq!(StateData::from_bytes(raw).is_ok(), raw[0] & 0x0f == 2);
}

#[kani::proof]
fn a_checked_command_keeps_its_fields_apart() {
    let m = Measure {
        dead_time: kani::any(),
        threshold: kani::any(),
        clock_jitter: kani::any(),
        spad_pump: kani::any(),
        laser_pump: kani::any(),
        period_ms: kani::any(),
        ..Measure::LINUX
    };
    kani::assume(m.check().is_ok());
    let loaded: bool = kani::any();
    let c = m.encode(wire::CMD_MEASURE, m.kilo_iterations, loaded);
    // The deprecated and reserved bits stay clear.
    assert_eq!(c[2] & 4, 0);
    assert_eq!(c[2] & 3, if loaded { 3 } else { 0 });
    assert_eq!((c[2] >> 3) & 7, m.dead_time);
    assert_eq!(c[2] >> 6, 1);
    assert_eq!(c[3] & 0x71, 0);
    assert_eq!((c[6] & 0x3f, c[6] >> 6), (m.threshold, m.clock_jitter));
    assert_eq!(c[10], wire::CMD_MEASURE);
}

#[kani::proof]
fn thresholds_round_trip() {
    let t = Thresholds {
        persistence: kani::any(),
        low_mm: kani::any(),
        high_mm: kani::any(),
    };
    let [a, b, c, d, e, cmd] = t.encode();
    assert_eq!(cmd, wire::CMD_WRITE_CONFIG);
    assert_eq!(Thresholds::decode([a, b, c, d, e]), t);
}

#[kani::proof]
fn uncorrected_distances_pass_unchanged() {
    let mm: u16 = kani::any();
    let mut c = ClockRatio::new();
    assert_eq!(c.correct(mm), mm);
    // One pair, or pairs without the valid bit, never change the ratio.
    c.add(kani::any(), kani::any());
    let t: u32 = kani::any();
    kani::assume(t & 1 == 0);
    c.add(kani::any(), t);
    assert_eq!(c.correct(mm), mm);
}
