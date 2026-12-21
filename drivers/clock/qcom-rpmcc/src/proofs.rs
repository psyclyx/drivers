use crate::{Clock, Output};
use clock::Demand;
#[kani::proof]
fn bindings() {
    let id: u16 = kani::any();
    if let Ok(out) = Output::decode(id) {
        assert_eq!(out.id(), Some(id));
        assert_eq!(out.active_only, id & 1 != 0);
    }
}
#[kani::proof]
fn rates() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    kani::assume(a > 0 && b > 0);
    let out = Clock::Snoc
        .votes(Demand::Rate(u64::from(a)), Demand::Rate(u64::from(b)))
        .unwrap();
    let hz = u64::from(a.max(b));
    let active = u64::from(out.active) * 1000;
    assert!(active >= hz && active - hz < 1000);
    assert_eq!(out.sleep, a.div_ceil(1000));
    assert!(out.active >= out.sleep);
}
