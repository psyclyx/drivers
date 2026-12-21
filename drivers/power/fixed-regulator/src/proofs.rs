//! Output policy and voltage limits.
use crate::Config;
use gpio::Line;
#[kani::proof]
fn target() {
    let requested: bool = kani::any();
    let mut cfg = Config::switched(
        Line {
            pin: (),
            active_low: kani::any(),
        },
        None,
    );
    cfg.always_on = kani::any();
    assert_eq!(cfg.target(requested), cfg.always_on || requested);
    assert!(Config::wired(None).target(requested));
}
#[kani::proof]
fn range() {
    let uv: u32 = kani::any();
    let low: u32 = kani::any();
    let high: u32 = kani::any();
    assert_eq!(
        Config::wired(Some(uv)).supports(low, high),
        low <= uv && uv <= high && uv > 0
    );
    assert!(!Config::wired(None).supports(low, high));
}
