use crate::{Contact, Frame};
#[kani::proof]
fn single_slot() {
    let slot: u8 = kani::any();
    let mut f = Frame::default();
    let c = Contact {
        x: kani::any(),
        ..Contact::default()
    };
    let ok = f.insert(slot, c);
    assert_eq!(ok, slot < 10);
    assert!(!f.insert(slot, Contact::default()));
    assert_eq!(f.get(slot).copied(), ok.then_some(c));
    assert_eq!(f.count(), u32::from(ok));
    assert_eq!(f.remove(slot), ok.then_some(c));
    assert_eq!(f.remove(slot), None);
    assert_eq!(f.active(), 0);
}

#[kani::proof]
#[kani::unwind(8)]
fn repeated_setting_retains_other_modes() {
    use crate::control::{Edge, Setting, Settings};
    let (first, second, headset, game): (bool, bool, bool, bool) = kani::any();
    let mut s = Settings::NONE;
    s.record(Setting::Charging(first));
    s.record(Setting::Edge(Edge::Portrait));
    s.record(Setting::Game(game));
    s.record(Setting::Headset(headset));
    s.record(Setting::Charging(second));
    let mut values = s.active();
    assert_eq!(values.next(), Some(Setting::Edge(Edge::Portrait)));
    assert_eq!(values.next(), Some(Setting::Charging(second)));
    assert_eq!(values.next(), Some(Setting::Headset(headset)));
    assert_eq!(values.next(), Some(Setting::Game(game)));
    assert!(values.next().is_none());
}
