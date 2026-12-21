//! Brightness, panel ID and timing checks.
use crate::{
    Revision,
    mode::{binned, opr},
};
#[kani::proof]
fn brightness() {
    let b: u16 = kani::any();
    let v = binned(b);
    assert!((v == 176 && b <= 240) || (v == 365 && b > 240 && b <= 686) || (v == 758 && b > 686));
}
#[kani::proof]
fn opr_threshold() {
    let n: u16 = kani::any();
    if let Some(v) = opr(n) {
        assert!(v <= 100 && n <= 1023);
        assert!((v > 85) == (n >= 875));
    } else {
        assert!(n > 1023);
    }
}
#[kani::proof]
fn revision() {
    let id: u32 = kani::any();
    let raw = Revision::from_id(id);
    assert!(id == 0x22a4_040a || raw == Revision::from_id(id & 0xff00));
}

#[kani::proof]
fn damage() {
    let resolution = if kani::any() {
        crate::Resolution::Fhd
    } else {
        crate::Resolution::Wqhd
    };
    let dirty = fb::Rect {
        x1: kani::any(),
        y1: kani::any(),
        x2: kani::any(),
        y2: kani::any(),
    };
    let bounds = resolution.bounds();
    if let Ok(region) = resolution.damage(dirty) {
        assert_eq!(region.intersect(&bounds), Some(region));
        assert_eq!(region.intersect(&dirty), Some(dirty));
        assert_eq!(region.width(), bounds.width());
        assert_eq!(region.y1 % 42, 0);
        assert_eq!(region.y2 % 42, 0);
        assert!(dirty.y1 - region.y1 < 42 && region.y2 - dirty.y2 < 42);
    } else {
        assert!(
            !dirty.is_visible()
                || dirty.x1 < 0
                || dirty.y1 < 0
                || dirty.x2 > bounds.x2
                || dirty.y2 > bounds.y2
        );
    }
}

#[kani::proof]
fn aligned_command_never_skips_a_target() {
    let interval = kani::any::<u32>();
    let phase = kani::any::<u32>();
    let overhead = kani::any::<u32>();
    let future = kani::any();
    const TE: u32 = 4166;
    const FRAME: u32 = 8333;
    kani::assume(interval >= TE && phase < interval && overhead < TE);
    let delay = crate::sync::phase_delay(phase, interval, FRAME, TE, overhead, future);
    assert!(delay <= FRAME + overhead - TE);
    if delay != 0 {
        let remaining = if future { phase } else { interval - phase };
        assert!(remaining <= FRAME + overhead);
        assert!(remaining - delay == TE || remaining == delay);
    }
}

#[kani::proof]
fn normal_light_minimum_respects_pixel_off() {
    let mut s = crate::Settings::new(crate::Mode {
        resolution: crate::Resolution::Wqhd,
        scan: crate::Scan::Variable(crate::Te::Hz240),
    });
    s.brightness = kani::any();
    kani::assume(s.brightness <= 4095);
    let rev = if kani::any() {
        Revision::Proto1
    } else if kani::any() {
        Revision::Proto11
    } else {
        Revision::Mp
    };
    match s.dbv(rev) {
        None => assert_eq!(s.brightness, 0),
        Some(v) => {
            assert!(s.brightness > 0 && v >= rev.levels().0 && v <= 4095);
            assert_eq!(v, s.brightness.max(rev.levels().0));
        }
    }
}

#[kani::proof]
fn temperature_codes_are_bounded_monotone_and_revision_adjusted() {
    let first: i32 = kani::any();
    let last: i32 = kani::any();
    kani::assume(first <= last);
    let early = Revision::Proto11.compensation(first);
    let late = Revision::Mp.compensation(first);
    assert!((10..=49).contains(&late));
    assert!((late..=49).contains(&early));
    assert!(early - late <= 10);
    assert!(late <= Revision::Mp.compensation(last));
    assert!(early <= Revision::Proto11.compensation(last));
}
