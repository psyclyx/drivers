//! Client masks, counters, queue pressure and top scratch bank.
use hw::{Instant, time::ms};
use lwis::{
    Broker, ClientQueue, Control, Envelope, Event, EventError, EventId, Flags, Scratch, Source,
    Subscription, Tracker,
    event::{PAGE_FAULT, QUEUE_OVERFLOW},
    top::Heartbeat,
};
use proptest::prelude::*;

#[derive(Default)]
struct Device {
    calls: Vec<(EventId, bool)>,
    refuse: bool,
}
impl Source for Device {
    type Error = ();
    fn set_enabled(&mut self, id: EventId, on: bool) -> Result<(), ()> {
        if self.refuse {
            return Err(());
        }
        self.calls.push((id, on));
        Ok(())
    }
}
const ID: EventId = EventId::irq(3, 17);
const AT: Instant = Instant::from_nanos(72);

#[test]
fn first_and_last_votes_with_per_client_one_shot() {
    let mut rows = [Tracker::new(EventId::irq(3, 20)), Tracker::new(ID)];
    let mut b = Broker::new(3, &mut rows).unwrap();
    let mut dev = Device::default();
    b.set(&mut dev, ID, 0, Control::IRQ).unwrap();
    b.set(&mut dev, ID, 63, Control::ONCE | Control::QUEUE)
        .unwrap();
    b.set(&mut dev, ID, 0, Control::IRQ | Control::QUEUE)
        .unwrap();
    assert_eq!(dev.calls, [(ID, true)]);
    let d = b.emit(&mut dev, ID, AT, true).unwrap();
    assert!(d.queued(0) && d.queued(63) && !d.queued(64));
    assert_eq!(d.events().map(|e| e.counter).collect::<Vec<_>>(), [1, 2]);
    assert_eq!(d.overflow.unwrap().id, ID.overflow());
    assert_eq!(b.counter(ID.overflow()), Ok(2));
    assert_eq!(b.control(ID, 63), Ok(Control::NONE));
    assert_eq!(b.emit(&mut dev, ID, AT, false).unwrap().queues, 1);
    assert_eq!(dev.calls, [(ID, true)]);
    b.close(&mut dev, 0).unwrap();
    assert_eq!(dev.calls, [(ID, true), (ID, false)]);
    assert_eq!(b.counter(ID), Ok(0));
    b.set(&mut dev, ID, 1, Control::ONCE).unwrap();
    b.emit(&mut dev, ID, AT, false).unwrap();
    assert_eq!(b.enabled(ID), Ok(false));
    assert_eq!(&dev.calls[2..], &[(ID, true), (ID, false)]);
}
#[test]
fn provider_failure_does_not_publish_a_subscription_change() {
    let mut rows = [Tracker::new(ID)];
    let mut b = Broker::new(3, &mut rows).unwrap();
    let mut dev = Device {
        refuse: true,
        ..Device::default()
    };
    assert_eq!(
        b.set(&mut dev, ID, 0, Control::IRQ),
        Err(Subscription::Source(()))
    );
    assert_eq!(b.enabled(ID), Ok(false));
    dev.refuse = false;
    b.set(&mut dev, ID, 0, Control::ONCE).unwrap();
    dev.refuse = true;
    assert_eq!(
        b.emit(&mut dev, ID, AT, false),
        Err(Subscription::Source(()))
    );
    assert_eq!(b.counter(ID), Ok(0));
    assert_eq!(b.control(ID, 0), Ok(Control::ONCE));
    dev.refuse = false;
    assert_eq!(b.emit(&mut dev, ID, AT, false).unwrap().event.counter, 1);
}
#[test]
fn reject_unknown_or_aliased_controls() {
    let mut rows = [Tracker::new(ID), Tracker::new(ID.overflow())];
    assert!(matches!(
        Broker::new(3, &mut rows),
        Err(EventError::Duplicate(ID))
    ));
    let mut b = Broker::new(3, &mut rows[..1]).unwrap();
    let mut dev = Device::default();
    for flags in [Control::IRQ | Control::ONCE, Control::QUEUE, Control(8)] {
        assert_eq!(
            b.set(&mut dev, ID, 0, flags),
            Err(Subscription::Event(EventError::Flags(flags)))
        );
    }
    assert_eq!(b.control(ID, 64), Err(EventError::Client(64)));
    let unknown = EventId::irq(3, 99);
    assert_eq!(b.counter(unknown), Err(EventError::Unknown(unknown)));
    assert_eq!(EventId::from_raw(0), None);
    assert_eq!(EventId::from_raw(1 << 59), None);
    assert_eq!(dev.calls.len(), 0);
}
#[test]
fn forwarded_counter_and_time_survive_a_top_bridge() {
    let mut rows = [Tracker::new(ID)];
    let mut b = Broker::new(4, &mut rows).unwrap();
    let mut dev = Device::default();
    b.set(&mut dev, ID, 2, Control::QUEUE).unwrap();
    let input = Event {
        id: ID.overflow(),
        counter: 64,
        at: AT,
    };
    let d = b.forward(input).unwrap();
    assert_eq!(d.event, input);
    assert_eq!(d.queues, 4);
    assert_eq!(b.counter(ID), Ok(64));
    assert_eq!(dev.calls.len(), 0);
    assert_eq!(
        b.emit(&mut dev, ID, AT, false),
        Err(Subscription::Event(EventError::Invalid(ID)))
    );
}
#[test]
fn critical_fifo_and_overflow_have_priority_without_reordering_data() {
    let mut q = ClientQueue::<u16, 2, 1>::new(3);
    let make = |n| Envelope {
        event: Event {
            id: ID,
            counter: u64::from(n),
            at: AT,
        },
        payload: Some(n),
    };
    q.push(make(1)).unwrap();
    q.push(make(2)).unwrap();
    assert_eq!(q.push(make(3)), Err(make(3)));
    assert_eq!(q.push(make(4)), Err(make(4)));
    assert_eq!(q.dropped(), 2);
    let error = Envelope {
        event: Event {
            id: EventId::new(3, PAGE_FAULT, Flags::NONE).unwrap(),
            counter: 1,
            at: AT,
        },
        payload: Some(9),
    };
    q.push_error(error).unwrap();
    assert_eq!(q.push_error(error), Err(error));
    assert_eq!(q.front(), Some(&error));
    assert_eq!(q.pop(), Some(error));
    let overflow = q.pop().unwrap();
    assert_eq!(overflow.event.id.code(), QUEUE_OVERFLOW);
    assert_eq!(overflow.event.counter, 2);
    assert_eq!(q.pop(), Some(make(1)));
    q.push(make(5)).unwrap();
    assert_eq!(q.pop(), Some(make(2)));
    assert_eq!(q.pop(), Some(make(5)));
    assert!(q.is_empty());
    let mut disabled = ClientQueue::<u16, 0, 0>::new(3);
    assert_eq!(disabled.push(make(4)), Err(make(4)));
    assert_eq!(disabled.pop().unwrap().event.id.code(), QUEUE_OVERFLOW);
}
#[test]
fn top_bank_has_checked_ranges_and_masked_updates() {
    let mut scratch = Scratch::new();
    scratch.write(14, &[0x21, 0x43]).unwrap();
    assert_eq!(scratch.write(15, &[9, 10]), None);
    assert_eq!(scratch.modify(15, 0x0f, 0xf6), Some(0x46));
    assert_eq!(scratch.read(14, 2), Some([0x21, 0x46].as_slice()));
    assert_eq!(scratch.read(2, usize::MAX), None);
    assert_eq!(scratch.read(16, 0), None);
    scratch.clear();
    assert_eq!(scratch.read(0, 16), Some([0; 16].as_slice()));
}
#[test]
fn heartbeat_tracks_one_absolute_deadline() {
    let mut timer = Heartbeat::default();
    assert!(!timer.tick(AT));
    timer.enable(AT, true);
    assert!(timer.tick(AT));
    timer.enable(AT + ms(2), true);
    assert!(!timer.tick(AT + ms(9)));
    assert!(timer.tick(AT + ms(10)));
    assert!(timer.tick(AT + ms(71)));
    assert_eq!(timer.deadline(), Some(AT + ms(81)));
    timer.enable(AT, false);
    assert_eq!(timer.deadline(), None);
}
proptest! {
    #[test]
    fn event_fields_are_independent(owner in any::<u16>(),code in any::<u32>()){
        let id=EventId::irq(owner,code);
        prop_assert_eq!(id.owner(),owner);
        prop_assert_eq!(id.code(),code);
        prop_assert_eq!(id.flags(),Flags::IRQ);
        prop_assert_eq!(id.overflow().base(),id);
        prop_assert_eq!(EventId::from_raw(id.raw()),Some(id));
    }
    #[test]
    fn latest_registration_wins(actions in prop::collection::vec((0u8..64,any::<bool>()),0..48)){
        let mut rows=[Tracker::new(ID)];
        let mut b=Broker::new(3,&mut rows).unwrap();
        let mut dev=Device::default();
        let mut enabled=0u64;
        for (client,on) in actions{
            let bit=1<<client;
            if on{enabled|=bit;}else{enabled&=!bit;}
            b.set(&mut dev,ID,client,if on{Control::IRQ}else{Control::NONE}).unwrap();
            prop_assert_eq!(b.enabled(ID),Ok(enabled!=0));
            prop_assert_eq!(dev.calls.len()%2,usize::from(enabled!=0));
        }
    }
}
