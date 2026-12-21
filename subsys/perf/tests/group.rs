//! Pinned handles, sharing, partial binding and retry.
use hw::Kind;
use perf::{Activity, Counters, Event, Group, sources};
use proptest::prelude::*;
#[derive(Default)]
struct Bank {
    active: Vec<Event>,
    limit: usize,
    reads: u64,
    fail_close: bool,
}
impl Counters for Bank {
    type Id = usize;
    type Error = Kind;
    fn open(&mut self, e: Event) -> Result<usize, Kind> {
        if self.active.len() >= self.limit {
            return Err(Kind::Device);
        }
        let slot = self.active.len();
        self.active.push(e);
        Ok(slot)
    }
    fn read(&mut self, id: usize) -> Result<u64, Kind> {
        assert!(id < self.active.len());
        self.reads += 1;
        Ok(self.reads)
    }
    fn close(&mut self, id: usize) -> Result<(), Kind> {
        assert_eq!(self.active.len(), id + 1);
        if self.fail_close && id == 1 {
            return Err(Kind::Device);
        }
        self.active.pop();
        Ok(())
    }
}
#[test]
fn partial() {
    let a = Some(Event::Activity(Activity::Instructions));
    let b = Some(Event::Raw(3));
    let mut bank = Bank {
        limit: 1,
        ..Bank::default()
    };
    let mut group = Group::new([a, b, None, b, a, Some(Event::Raw(4))]);
    assert!(group.released());
    assert!(group.start(&mut bank).is_err());
    assert!(!group.ready());
    assert_eq!(group.sample(&mut bank).unwrap(), None);
    assert_eq!(bank.reads, 0);
    bank.limit = 3;
    group.start(&mut bank).unwrap();
    group.start(&mut bank).unwrap();
    assert!(group.ready());
    assert_eq!(group.sample(&mut bank).unwrap(), Some([1, 2, 0, 2, 1, 3]));
    bank.fail_close = true;
    assert!(group.stop(&mut bank).is_err());
    assert_eq!(bank.active.len(), 2);
    assert!(!group.ready());
    bank.fail_close = false;
    group.stop(&mut bank).unwrap();
    assert!(bank.active.is_empty() && group.released());
}
proptest! {
#[test]
fn first(codes in prop::array::uniform16(0u16..10)){
    let events=codes.map(|c|(c!=9).then_some(Event::Raw(c)));
    let map=sources(events);
    for i in 0..16{
        let expected=events[i].and_then(|value|events.iter().position(|e|*e==Some(value)));
        prop_assert_eq!(map[i],expected);
    }
}
}
