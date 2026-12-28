use crate::{
    Clock, Output,
    clocks::{gate, scale},
};
use clock::Demand;
use rpmh::bcm::{COMMIT, MAX, VALID};
#[kani::proof]
fn bindings() {
    let id: u16 = kani::any();
    if let Ok(out) = Output::decode(id) {
        assert!(usize::from(id) < crate::clocks::BINDINGS);
        assert_eq!(out.div == 0, out.clock.scales());
        assert!(!(out.clock.scales() && out.active_only));
        let xo: u32 = kani::any();
        assert!(out.rate(xo).is_none_or(|r| r <= xo));
    }
}
/// The sleep vote never exceeds the active one.
#[kani::proof]
fn gates() {
    let i: usize = kani::any();
    kani::assume(i < Clock::ALL.len());
    let (normal, active): (bool, bool) = (kani::any(), kani::any());
    let v = gate(Clock::ALL[i], normal, active);
    assert_eq!(v.active != 0, normal || active);
    assert_eq!(v.sleep.unwrap() != 0, normal);
    assert!(v.sleep.unwrap() <= v.active);
}
/// A rate vote always covers the request unless it saturates.
#[kani::proof]
#[kani::stub(u64::div_ceil, hw::stubs::div_ceil)]
fn rates() {
    let hz = u64::from(kani::any::<u32>());
    let unit = u64::from(kani::any::<u16>());
    kani::assume(hz > 0);
    let v = scale(Demand::Rate(hz), unit).unwrap().active;
    let steps = u64::from(v & MAX);
    assert_eq!(v & !MAX, COMMIT | VALID);
    assert!(steps == u64::from(MAX) || steps * unit.max(1) >= hz);
    assert!(steps >= 1);
    assert_eq!(scale(Demand::Off, unit).unwrap().active, COMMIT);
}
