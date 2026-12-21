use crate::{Filter, Irq, wire};
use usb_pd::{Completion, Revision, Roles};
#[kani::proof]
fn fields() {
    let filter = Filter {
        partner: kani::any(),
        cable: kani::any(),
        reset: kani::any(),
    };
    assert_eq!(filter.bits() & !0x23, 0);
    assert_eq!(filter.bits() & 2 != 0, filter.cable);
    let roles = Roles {
        host: kani::any(),
        source: kani::any(),
        revision: if kani::any() {
            Revision::R2
        } else {
            Revision::R3
        },
    };
    let bits = wire::config(roles);
    assert_eq!(bits >> 3, roles.host as u8);
    assert_eq!(bits & 4 != 0, roles.source);
    assert_eq!(bits & 3, roles.revision as u8);
}
#[kani::proof]
fn priority() {
    let irq = Irq(kani::any());
    if irq.signal() {
        assert_eq!(irq.completion(kani::any()), Some(Completion::Discarded));
    } else if irq.0 & 0x10 != 0 {
        assert_eq!(irq.completion(false), Some(Completion::Failed));
    }
}
#[kani::proof]
fn coalesced_irq() {
    use charger::pd::Interrupt;
    let bits: u8 = kani::any();
    let hard: bool = kani::any();
    match crate::policy::signal(hard, Irq(bits)) {
        Some(Interrupt::Hard) => assert!(hard),
        Some(Interrupt::Fast) => assert!(!hard && bits & 0x80 != 0),
        Some(Interrupt::Loss) => assert!(!hard && bits & 0xc0 == 0x40),
        None => assert!(!hard && bits & 0xc0 == 0),
        Some(Interrupt::Detach) => unreachable!(),
    }
}
