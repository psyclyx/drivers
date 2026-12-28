//! Codes and numbers over all inputs.
use crate::{Controller, Handler, call, ctrl::State};
use smccc::{Monitor, Registers};

/// Exactly the negative numbers are errors, and others come back unchanged.
#[kani::proof]
fn negative_is_an_error() {
    let x0: u64 = kani::any();
    match call::check(x0) {
        Ok(v) => assert!(v == x0 && x0 >> 63 == 0),
        Err(_) => assert!(x0 >> 63 == 1),
    }
}
// Any answer to any call.
struct Any;
impl Monitor for Any {
    type Error = hw::Kind;
    fn invoke(&mut self, _: Registers) -> Result<Registers, hw::Kind> {
        if kani::any() {
            Ok([kani::any(), 0, 0, 0, 0, 0, 0, 0])
        } else {
            Err(hw::Kind::Gone)
        }
    }
}
/// A start succeeds for version 1 only, whatever the firmware says.
#[kani::proof]
#[kani::unwind(3)]
fn start_checks_the_version() {
    let mut c = Controller::<1>::new();
    let r = c.start(&hw::NopHal, &mut Any);
    assert!(r.is_ok() == (c.state() == State::Running));
    if let Ok(v) = r {
        assert!(v.major == 1);
    }
}
/// An event has no handler on a CPU before the firmware agreed, and none
/// is lost while the firmware may still call it.
#[kani::proof]
#[kani::unwind(3)]
fn an_event_in_use_stays() {
    let mut c = Controller::<1>::running_for_proofs();
    let h = Handler {
        entry: kani::any(),
        argument: kani::any(),
    };
    let (cpu, id) = (kani::any(), kani::any());
    if c.add(&mut Any, id, h).is_err() {
        return;
    }
    let has = c.register(&mut Any, cpu, id).is_ok();
    let gone = has && c.unregister(&mut Any, cpu, id).is_ok();
    assert!(c.remove(id).is_ok() == (!has || gone));
}
