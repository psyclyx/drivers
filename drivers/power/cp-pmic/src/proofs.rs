//! PMIC window and configuration invariants.
use crate::{Config, Step, regs};
use hw::time::ms;
#[kani::proof]
fn window() {
    let r: u16 = kani::any();
    if regs::writable(r) {
        assert!(regs::readable(r));
        assert_eq!(r >> 8, 6);
        assert!((0x75..=0x7d).contains(&(r as u8)));
    }
    if regs::readable(r) {
        assert!((3..=6).contains(&(r >> 8)));
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn validate_before_write() {
    let sid: u8 = kani::any();
    let otp: u16 = kani::any();
    let step = || Step {
        register: kani::any(),
        value: kani::any(),
        delay: ms(0),
    };
    let entries = [step(), step()];
    let valid = Config::new(sid, otp, &entries).validate().is_ok();
    assert_eq!(
        valid,
        sid <= 15
            && regs::readable(otp)
            && regs::writable(entries[0].register)
            && regs::writable(entries[1].register)
    );
}
