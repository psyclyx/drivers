//! Edge selection and event semantics.
use crate::{Action, Button, Source, Wake};
use gpio::{Line, Trigger};
#[kani::proof]
fn wake() {
    let active_low: bool = kani::any();
    let edge = Wake::Assert.trigger(active_low).unwrap();
    let release = Wake::Release.trigger(active_low).unwrap();
    assert!(edge.asserted(active_low, !active_low));
    assert!(release.asserted(!active_low, active_low));
    assert_eq!(Wake::Any.trigger(active_low), Some(Trigger::Both));
    assert_eq!(Wake::Disabled.trigger(active_low), None);
}
#[kani::proof]
fn events() {
    let level: bool = kani::any();
    let value: i32 = kani::any();
    let mut b = Button::key(
        Line {
            pin: (),
            active_low: kani::any(),
        },
        kani::any(),
    );
    let event = b.event(level).unwrap();
    assert_eq!(event.code, b.code);
    assert_eq!(event.value, i32::from(level));
    b.action = Action::Absolute(value);
    assert_eq!(b.event(level).map(|e| e.value), level.then_some(value));
}

#[kani::proof]
#[kani::unwind(4)]
fn hold() {
    use crate::combo::{Combo, Key, Notice};
    use hw::{Instant, time::ns};
    let start: u32 = kani::any();
    let elapsed: u32 = kani::any();
    let hold: u32 = kani::any();
    let code: u16 = kani::any();
    let mut combo = Combo::new([Key { code, down: true }], ns(hold.into()), None).unwrap();
    let begin = Instant::from_nanos(start.into());
    let now = begin + ns(elapsed.into());
    assert_eq!(combo.key(begin, code, true).unwrap(), None);
    assert_eq!(combo.key(now, code, true).unwrap(), None);
    assert!(combo.stay_awake());
    let delivered = elapsed >= hold;
    assert_eq!(
        combo.service(now).unwrap(),
        delivered.then_some(Notice::Press)
    );
    assert_eq!(combo.service(now).unwrap(), None);
    let release = if kani::any() {
        combo.stop()
    } else {
        combo.key(now, code, false).unwrap()
    };
    assert_eq!(release, delivered.then_some(Notice::Release));
    assert_eq!(combo.stop(), None);
    assert_eq!(combo.deadline(), None);
    assert!(!combo.stay_awake());
}

#[kani::proof]
fn cover() {
    let code: u16 = kani::any();
    let attached: bool = kani::any();
    let b = Button::mkh100a((), code);
    let Source::Gpio(line) = b.source else {
        unreachable!()
    };
    // Low while attached, and either change of the level wakes.
    let level = !attached;
    assert_eq!(line.invert_if_needed(level), attached);
    let wake = b.wake.trigger(line.active_low).unwrap();
    assert!(wake.asserted(level, !level));
    let event = b.event(attached).unwrap();
    assert_eq!((event.action, event.code), (Action::Switch, code));
    assert_eq!(event.value, i32::from(attached));
}
