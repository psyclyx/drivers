//! Listener lifetime, restart handshakes and independent transaction IDs.
mod common;
use common::{SERVICE, domain, fast, listener, locator, world};
use hw::{
    Bound, NopHal,
    time::{ms, us},
};
use ipc_model::Queue;
use proptest::prelude::*;
use qcom_pdr::{
    Cause, Change, Domain, Error, Event, Fault, Invalid, Lookup, Name, Notifier, Receipt, Request,
    Root, ServiceState as State, State as Link, Timeouts, Wait,
};
use qcom_pdr_model::{Fault as Peer, Model, ModelConfig, Service, indication, reply};
use qmi::Status;
use qmi::servreg::notify;
fn ignored(_: Change) {}
#[test]
fn subscription_query_and_stop() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 2];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    assert_eq!(c.domain(), domain());
    let mut changes = Vec::new();
    let mut capture = |v| changes.push(v);
    let result = s
        .run(c.execute(&mut p, &s, Request::Register(true), &mut capture))
        .unwrap();
    assert_eq!(result.current, State::Up);
    assert_eq!(result.reported, Some(State::Up));
    assert!(c.registered() && p.subscribed);
    assert!(c.stop(&s).is_err());
    p.state = State::EarlyDown;
    let result = s
        .run(c.execute(&mut p, &s, Request::Query, &mut capture))
        .unwrap();
    assert_eq!(result.current, State::EarlyDown);
    s.run(c.execute(&mut p, &s, Request::Register(false), &mut capture))
        .unwrap();
    assert_eq!(changes.len(), 2);
    assert_eq!(changes[0].cause, Cause::Registration);
    assert_eq!(changes[1].cause, Cause::Query);
    assert!(!c.registered() && !p.subscribed);
    c.stop(&s).unwrap();
}
#[test]
fn restart_requires_three_independent_acks() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 2];
    let mut c = listener(&mut entries);
    let mut p = Model::new(ModelConfig {
        service: Service::Notify(domain()),
        barrier: true,
        ..ModelConfig::default()
    });
    c.start(&s).unwrap();
    s.run(c.execute(&mut p, &s, Request::Register(true), &mut ignored))
        .unwrap();
    let mut events = Vec::new();
    let result = s
        .run_within(
            ms(4),
            c.execute(&mut p, &s, Request::Restart, &mut |v| events.push(v)),
        )
        .unwrap()
        .unwrap();
    assert_eq!(result.request, Request::Restart);
    assert_eq!(result.current, State::Up);
    assert_eq!(events.len(), 3);
    assert_eq!(events[0].current, State::EarlyDown);
    assert_eq!(events[1].current, State::Down);
    assert_eq!(events[2].current, State::Up);
    assert_eq!(p.acknowledgements, [1, 2, 3]);
    assert_eq!(p.history[1].id, notify::RESTART);
    for (i, header) in p.history.iter().enumerate().skip(2) {
        assert_eq!(header.id, notify::ACK);
        assert_ne!(header.transaction, p.history[1].transaction);
        assert_eq!(events[i - 2].cause, Cause::Indication((i - 1) as u16));
    }
    assert!(!c.pending());
    assert_eq!(c.outstanding(), 0);
}
#[test]
fn acknowledgement_without_waiting_for_its_reply() {
    let s = world();
    let mut entries = [Receipt::EMPTY];
    let mut c = listener(&mut entries).without_ack_replies();
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    for (id, state) in [(1, State::Up), (2, State::Down)] {
        p.update(state);
        assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Update(id)));
        assert_eq!(c.outstanding(), 1);
        assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Sent(id)));
        assert_eq!(c.outstanding(), 0);
        // Even a rejection comes too late to matter.
        let header = *p.history.last().unwrap();
        assert_eq!(header.id, notify::ACK);
        p.queue.clear();
        p.queue.push_back(reply(
            header,
            Status {
                result: 1,
                error: 3,
            },
            None,
        ));
        assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Progress));
    }
    assert_eq!(c.current(), State::Down);
    let result = s
        .run(c.execute(&mut p, &s, Request::Restart, &mut ignored))
        .unwrap();
    assert_eq!(result.request, Request::Restart);
    assert_eq!(c.state(), Link::Online);
}
#[test]
fn sm8850_waits_five_seconds() {
    let s = world();
    let mut entries = [Receipt::EMPTY];
    let bound = Bound::new(Timeouts::SM8850.notify.limit, ms(10));
    let mut c = Notifier::new(domain(), &mut entries, bound).unwrap();
    let mut p = Model::listener(domain());
    p.inject(Peer::Missing);
    c.start(&s).unwrap();
    let r = s.run(c.execute(&mut p, &s, Request::Query, &mut ignored));
    let Err(Error::Timeout { timeout, .. }) = r else {
        panic!("{r:?}")
    };
    assert_eq!(timeout.after, ms(5000));
}
#[test]
fn stale_query_must_not_override_an_update() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 2];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    c.begin(&s, Request::Query).unwrap();
    assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Progress));
    p.update(State::Down);
    p.queue.swap(0, 1);
    assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Update(1)));
    assert_eq!(c.current(), State::Down);
    assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Sent(1)));
    assert_eq!(c.step(&mut p, &s, &mut ignored), Ok(Event::Replied));
    assert!(c.take().is_err());
    s.run(c.drain(&mut p, &s, &mut ignored)).unwrap();
    let result = c.take().unwrap();
    assert_eq!(result.reported, Some(State::Up));
    assert_eq!(result.current, State::Down);
}
#[test]
fn duplicate_indications_and_foreign_path() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 3];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    let other = Domain {
        name: Name::new(b"host/peer/other").unwrap(),
        ..domain()
    };
    p.queue.push_back(indication(other, 1, State::Down));
    p.queue.push_back(indication(domain(), 2, State::Up));
    p.queue.push_back(indication(domain(), 2, State::Up));
    p.queue.push_back(indication(domain(), 3, State::Up));
    let mut count = 0;
    let mut handle = |_: Change| count += 1;
    assert_eq!(c.step(&mut p, &s, &mut handle), Ok(Event::Progress));
    assert_eq!(c.step(&mut p, &s, &mut handle), Ok(Event::Update(2)));
    assert_eq!(p.history.len(), 0);
    s.run(c.drain(&mut p, &s, &mut handle)).unwrap();
    assert_eq!(count, 1);
    assert_eq!(p.acknowledgements, [2, 3]);
}
#[test]
fn receipt_queue_overflow_requires_disconnect() {
    let s = world();
    let mut entries = [Receipt::EMPTY];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    p.update(State::Up);
    p.update(State::Down);
    c.step(&mut p, &s, &mut ignored).unwrap();
    assert_eq!(
        s.run(c.drain(&mut p, &s, &mut ignored)),
        Err(Error::Device(Fault::Overflow))
    );
    assert_eq!(c.state(), Link::Failed);
    let mut change = None;
    c.disconnect(&s, Root::Watchdog, &mut |v| change = Some(v));
    assert_eq!(change.unwrap().cause, Cause::Root(Root::Watchdog));
    assert_eq!(c.current(), State::Down);
    assert_eq!(c.outstanding(), 0);
    assert!(!c.registered());
}
#[test]
fn conflicting_nested_id_fails() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 2];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    p.queue.push_back(indication(domain(), 9, State::Up));
    p.queue.push_back(indication(domain(), 9, State::Down));
    c.step(&mut p, &s, &mut ignored).unwrap();
    assert_eq!(
        s.run(c.drain(&mut p, &s, &mut ignored)),
        Err(Error::Device(Fault::Listener))
    );
}
#[test]
fn ack_timeout_resume_and_service_rejection() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 2];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    p.update(State::Up);
    c.step(&mut p, &s, &mut ignored).unwrap();
    p.inject(Peer::Missing);
    let result = s.run(c.drain(&mut p, &s, &mut ignored));
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Listener,
            ..
        })
    ));
    assert_eq!(c.outstanding(), 1);
    assert!(c.begin(&s, Request::Query).is_err());
    p.queue.push_back(reply(p.history[0], Status::OK, None));
    p.queue.push_back(reply(p.history[0], Status::OK, None));
    s.run(c.drain(&mut p, &s, &mut ignored)).unwrap();
    assert_eq!(p.acknowledgements, [1]);
    p.inject(Peer::Reject(6));
    let error = s.run(c.execute(&mut p, &s, Request::Register(true), &mut ignored));
    assert_eq!(error, Err(Error::Device(Fault::Status(Status::failure(6)))));
    assert_eq!(c.state(), Link::Online);
    assert!(!c.registered());
    p.update(State::EarlyDown);
    c.step(&mut p, &s, &mut ignored).unwrap();
    p.inject(Peer::Reject(7));
    assert!(s.run(c.drain(&mut p, &s, &mut ignored)).is_err());
    assert_eq!(c.state(), Link::Failed);
}
#[test]
fn drop_wait_and_reconnect_after_root_failure() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 3];
    let mut c = listener(&mut entries);
    let mut p = Model::listener(domain());
    c.start(&s).unwrap();
    p.busy = 1;
    assert!(
        s.run_within(us(3), c.execute(&mut p, &s, Request::Query, &mut ignored))
            .is_none()
    );
    c.cancel(&s).unwrap();
    p.inject(Peer::Stale);
    assert!(
        s.run_within(
            us(3),
            c.execute(&mut p, &s, Request::Register(true), &mut ignored)
        )
        .is_none()
    );
    assert!(c.cancel(&s).is_err());
    let result = s.run(c.finish(&mut p, &s, &mut ignored)).unwrap();
    assert_eq!(result.current, State::Up);
    assert_eq!(p.history.len(), 1);
    p.vanish();
    assert_eq!(c.step(&mut p, &s, &mut ignored), Err(Error::Gone));
    let mut change = None;
    c.disconnect(&s, Root::Fatal, &mut |v| change = Some(v));
    assert_eq!(
        change,
        Some(Change {
            previous: State::Up,
            current: State::Down,
            cause: Cause::Root(Root::Fatal)
        })
    );
    assert_eq!(c.state(), Link::Stopped);
    c.start(&s).unwrap();
    let mut next = Model::listener(domain());
    let resumed = s
        .run(c.execute(&mut next, &s, Request::Register(true), &mut ignored))
        .unwrap();
    assert_eq!(resumed.current, State::Up);
}
#[test]
fn invalid_registration() {
    assert!(matches!(
        Notifier::new(Domain::EMPTY, &mut [Receipt::EMPTY], fast().notify),
        Err(Error::Invalid(Invalid::Name))
    ));
    assert!(matches!(
        Notifier::new(domain(), &mut [], fast().notify),
        Err(Error::Invalid(Invalid::Storage))
    ));
}
#[test]
fn future_sizes_and_send() {
    let h = NopHal;
    let mut receipts = [Receipt::EMPTY; 2];
    let mut records = [Domain::EMPTY; 2];
    let mut client = listener(&mut receipts);
    let mut database = locator(&mut records);
    let mut port = Queue::new(1, 4096);
    let mut handle = ignored;
    {
        let f = database.lookup(&mut port, &h, SERVICE);
        hw::testing::assert_send(&f);
        println!("lookup {}", size_of_val(&f));
    }
    {
        let f = database.execute(&mut port, &h, Lookup::Subscribe(true));
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = database.finish(&mut port, &h);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = client.execute(&mut port, &h, Request::Query, &mut handle);
        hw::testing::assert_send(&f);
        println!("request {}", size_of_val(&f));
    }
    {
        let f = client.finish(&mut port, &h, &mut handle);
        hw::testing::assert_send(&f);
        println!("complete {}", size_of_val(&f));
    }
    {
        let f = client.drain(&mut port, &h, &mut handle);
        hw::testing::assert_send(&f);
        println!("drain {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn service_events_are_ordered(ids in proptest::collection::vec(any::<bool>(),1..24)){
 let s=world();
 let mut slots=[Receipt::EMPTY;3];
 let mut c=listener(&mut slots);
 c.start(&s).unwrap();
 let mut p=Model::listener(domain());
 let mut changes=Vec::new();
 let mut previous=State::Uninitialized;
 let mut expected=Vec::new();
 for &up in &ids{
 let next=if up{State::Up}else{State::Down};
 if previous!=next{expected.push(next);previous=next;}
 p.update(next);
 c.step(&mut p,&s,&mut|v|changes.push(v.current)).unwrap();
 s.run(c.drain(&mut p,&s,&mut ignored)).unwrap();
 }
 prop_assert_eq!(changes,expected);
 prop_assert_eq!(p.acknowledgements.len(),ids.len());
 }
}

#[test]
fn stale_receipt_cannot_acknowledge_the_new_transport() {
    let s = world();
    let mut entries = [Receipt::EMPTY; 2];
    let mut c = listener(&mut entries);
    let mut p = ipc_model::Boot::new(Model::listener(domain()), 0);
    c.start(&s).unwrap();
    p.port.update(State::Up);
    c.step(&mut p, &s, &mut ignored).unwrap();
    assert_eq!(c.outstanding(), 1);
    p = ipc_model::Boot::new(Model::listener(domain()), 1);
    p.port.update(State::Down);
    assert_eq!(c.step(&mut p, &s, &mut ignored), Err(Error::Gone));
    assert_eq!(c.state(), Link::Failed);
    assert_eq!(p.port.history.len(), 0);
    c.disconnect(&s, Root::Watchdog, &mut ignored);
    c.start(&s).unwrap();
    c.step(&mut p, &s, &mut ignored).unwrap();
    s.run(c.drain(&mut p, &s, &mut ignored)).unwrap();
    assert_eq!(p.port.acknowledgements, [1]);
    c.stop(&s).unwrap();
    p = ipc_model::Boot::new(Model::listener(domain()), 2);
    c.start(&s).unwrap();
    s.run(c.execute(&mut p, &s, Request::Query, &mut ignored))
        .unwrap();
}
