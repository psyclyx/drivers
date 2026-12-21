//! Zone and counter bounds.
use crate::window::{highest, peak};
#[kani::proof]
fn highest_event() {
    let events: u8 = kani::any();
    let counts: u32 = kani::any();
    let z = highest(events, counts);
    assert!(z < 4);
    let flags = events & 15;
    if flags != 0 {
        assert_eq!(flags >> z, 1);
    } else if counts != 0 {
        assert!(counts >> (8 * z) > 0 && counts >> (8 * z) < 256);
    }
}
#[kani::proof]
fn peak_fits_one_extended_word() {
    let n: u32 = kani::any();
    let shift: u8 = kani::any();
    kani::assume(shift < 32);
    let unit = 1u32 << shift;
    kani::assume(n <= u32::MAX >> shift);
    let bytes = peak(n, unit);
    assert!(bytes <= 1u64 << 32);
    assert_eq!(bytes == 0, n == 0);
}

#[kani::proof]
fn ordering() {
    let old = u32::from(kani::any::<u8>());
    let next = u32::from(kani::any::<u8>());
    let decay: u8 = kani::any();
    let actual = crate::governor::smooth(old, next, decay);
    if next >= old || decay >= 100 {
        assert_eq!(actual, next);
    } else {
        assert!(next <= actual && actual <= old);
    }
}
#[kani::proof]
fn units() {
    let mib = u64::from(kani::any::<u16>());
    let bytes = mib << 20;
    assert_eq!(crate::governor::measured(bytes, 8), Some(mib as u32 * 125));
    assert_eq!(crate::governor::measured(bytes, 0), None);
}
#[kani::proof]
fn feedback_bounds() {
    let high: u32 = kani::any();
    let cfg = crate::Config {
        port: 0,
        timer_hz: 19_200_000,
        unit: 65_536,
        throttle: 0,
        mask: 0,
        matching: 0,
    };
    let g = crate::Governor::new(crate::Tuning::LINUX, high).unwrap();
    let zones = g.zones(cfg).unwrap();
    assert!(zones.up > 0 && zones.down <= zones.up);
    let plan = cfg.plan(zones).unwrap();
    assert!(plan.high <= 65535);
    assert!(plan.medium <= plan.high);
}
