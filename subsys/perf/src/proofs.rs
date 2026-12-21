//! Unique event ownership.
use crate::{Event, sources};
fn event() -> Option<Event> {
    if kani::any() {
        Some(Event::Raw(kani::any()))
    } else {
        None
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn aliases() {
    let events = [event(), event(), event()];
    let map = sources(events);
    for i in 0..3 {
        assert_eq!(map[i].is_some(), events[i].is_some());
        if let Some(j) = map[i] {
            assert!(j <= i);
            assert_eq!(events[j], events[i]);
            assert_eq!(map[j], Some(j));
            for k in 0..j {
                assert_ne!(events[k], events[i]);
            }
        }
    }
}
