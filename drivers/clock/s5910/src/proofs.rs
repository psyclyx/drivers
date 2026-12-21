//! Register permissions and provider policy.
use crate::{Config, Power, Step, regs};
use clock::Demand;
use hw::time::ms;
#[kani::proof]
#[kani::unwind(5)]
fn ranges() {
    let sid: u8 = kani::any();
    let r: u16 = kani::any();
    let steps = [Step {
        register: r,
        delay: ms(0),
        value: kani::any(),
    }];
    let cfg = Config::new(sid, &steps, &steps);
    assert_eq!(cfg.validate().is_ok(), sid < 16 && regs::writable(r));
    if cfg.validate().is_ok() {
        assert!(regs::readable(r));
        assert!(r <= 0x29a && r != 0x200);
        assert!(r < 9 || r >= 0x190);
    }
}
#[kani::proof]
fn fixed_reference() {
    let mut cfg = Config::new(1, &[], &[]);
    let hz: u64 = kani::any();
    let request: u64 = kani::any();
    cfg.reference_hz = core::num::NonZeroU64::new(hz);
    assert_eq!(cfg.power(Demand::Off), Ok(Power::Off));
    assert_eq!(cfg.power(Demand::Gate), Ok(Power::On));
    assert_eq!(
        cfg.power(Demand::Rate(request)) == Ok(Power::On),
        request > 0 && request <= hz
    );
}
