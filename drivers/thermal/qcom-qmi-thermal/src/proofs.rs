//! Trip inclusivity, sequence correlation, vote and release bounds.
use crate::{Action, Command, Device, Levels, Limits, Trip, ctrl::matches_read};
#[kani::proof]
fn trip_windows() {
    let low: i32 = kani::any();
    let high: i32 = kani::any();
    let v: i32 = kani::any();
    kani::assume(low < high);
    let limits = Limits {
        low: Some(low),
        high: Some(high),
    };
    assert_eq!(limits.trip(v) == Some(Trip::Low), v <= low);
    assert_eq!(limits.trip(v) == Some(Trip::High), v >= high);
}
#[kani::proof]
fn disabled_trip() {
    let v: i32 = kani::any();
    let high: i32 = kani::any();
    let limits = Limits {
        low: None,
        high: Some(high),
    };
    assert_eq!(limits.trip(v).is_some(), v >= high);
    assert_eq!(Limits::OFF.trip(v), None);
}
#[kani::proof]
fn report_correlation() {
    let a: usize = kani::any();
    let b: usize = kani::any();
    let seq: u32 = kani::any();
    let echo: u32 = kani::any();
    let allow: bool = kani::any();
    assert_eq!(
        matches_read(Command::Read(a), seq, b, Some(echo), allow),
        a == b && seq == echo
    );
    assert_eq!(
        matches_read(Command::Read(a), seq, b, None, allow),
        a == b && allow
    );
    assert!(!matches_read(Command::List, seq, b, Some(echo), allow));
}
fn levels(maximum: u8, vote: u8, subscribed: bool) -> Levels {
    Levels {
        maximum,
        vote: Some(vote),
        subscribed,
        current: None,
        requested: None,
    }
}
#[kani::proof]
fn level_bound() {
    let max: u8 = kani::any();
    let v: u8 = kani::any();
    let state = levels(max, 0, false);
    assert_eq!(state.check(v).is_ok(), v <= max);
}
#[kani::proof]
fn release_vote() {
    let v: u8 = kani::any();
    let on: bool = kani::any();
    let index: usize = kani::any();
    let d = Device {
        cooling: Some(levels(255, v, on)),
        ..Device::EMPTY
    };
    let cmd = d.release(index);
    assert_eq!(cmd.is_some(), on || v != 0);
    if on {
        assert_eq!(cmd, Some(Command::Cool(index, Action::Subscribe(false))));
    } else if v != 0 {
        assert_eq!(cmd, Some(Command::Cool(index, Action::Set(0))));
    }
}
#[kani::proof]
fn entered_sensor_limits() {
    let low: i32 = kani::any();
    let index: usize = kani::any();
    let mut d = Device::new(Device::EMPTY.name, None);
    assert!(d.release(index).is_none());
    d.thermal.as_mut().unwrap().limits.low = Some(low);
    assert_eq!(d.release(index), Some(Command::Trip(index, Limits::OFF)));
}
