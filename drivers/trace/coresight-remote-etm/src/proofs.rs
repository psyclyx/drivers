//! Discovery and lifecycle invariants.
use crate::{Action, State, service};
#[kani::proof]
fn identity() {
    let instance: u32 = kani::any();
    let s = service(instance);
    assert_eq!(s.is_ok(), instance <= 0x00ff_ffff);
    if let Ok(v) = s {
        assert_eq!(v.id, 0x33);
        assert_eq!(v.qmi_parts(), (1, instance));
    }
}
fn action() -> Action {
    match kani::any::<u8>() & 3 {
        0 => Action::Start,
        1 => Action::Stop,
        2 => Action::Suspend,
        _ => Action::Resume,
    }
}
#[kani::proof]
fn unconfirmed() {
    let a = action();
    assert!(a.plan(State::Detached).is_err());
    assert!(a.plan(State::Changing).is_err());
    if let Ok((to, send)) = a.plan(State::Unknown) {
        assert_eq!(a, Action::Stop);
        assert!(send);
        assert_eq!(to, State::Stopped);
    }
}
#[kani::proof]
fn enable() {
    let a = action();
    let state = match kani::any::<u8>() % 5 {
        0 => State::Idle,
        1 => State::Stopped,
        2 => State::Suspended,
        3 => State::Running,
        _ => State::Unknown,
    };
    if let Ok((to, send)) = a.plan(state) {
        if to == State::Running {
            assert!(send);
            assert!(
                a == Action::Start && matches!(state, State::Idle | State::Stopped)
                    || a == Action::Resume && state == State::Suspended
            );
        } else if !send {
            assert!(matches!(
                state,
                State::Idle | State::Stopped | State::Suspended
            ));
            assert_eq!(to, State::Stopped);
        }
    }
}
