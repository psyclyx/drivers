//! Lookup pagination, revision consistency and service publication.
mod common;
use common::{PATH, SERVICE, domain, fast, locator, registry, world};
use hw::{
    Bound,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_pdr::{
    Database, Discovery, Domain, Error, Fault, Invalid, Locator, Lookup, Name, State, Timeouts,
    Wait,
};
use qcom_pdr_model::Fault as Peer;
use qmi::Status;
use qmi::servreg::locator::{self as wire, Entry, List};
#[test]
fn absolute_offsets_and_complete_visibility() {
    let s = world();
    let mut records = [Domain::EMPTY; 10];
    let mut c = locator(&mut records);
    let mut p = registry(10, 3);
    assert_eq!(c.state(), State::Attached);
    assert!(c.begin(&s, Lookup::Resolve(SERVICE)).is_err());
    c.start(&s).unwrap();
    c.begin(&s, Lookup::Resolve(SERVICE)).unwrap();
    assert_eq!(c.step(&mut p, &s).unwrap(), Discovery::Progress);
    assert_eq!(c.step(&mut p, &s).unwrap(), Discovery::Progress);
    assert!(c.domains().is_none());
    let Database::Resolved(snapshot) = s.run(c.finish(&mut p, &s)).unwrap() else {
        panic!()
    };
    assert_eq!(p.offsets, [0, 3, 6, 9]);
    assert_eq!(snapshot.service.bytes(), SERVICE);
    assert_eq!(snapshot.revision, Some(1));
    assert_eq!(snapshot.count, 10);
    assert_eq!(c.snapshot(), Some(snapshot));
    assert_eq!(c.find(b"host/peer/7").unwrap().data, Some(7));
    assert_eq!(c.find(b"host"), None);
    assert_eq!(s.run(c.lookup(&mut p, &s, b"absent")).unwrap().len(), 0);
    c.stop(&s).unwrap();
    assert!(c.domains().is_none());
}
#[test]
fn rejects_revised_page_and_recovers() {
    let s = world();
    let mut records = [Domain::EMPTY; 8];
    let mut c = locator(&mut records);
    c.start(&s).unwrap();
    let mut p = registry(8, 4);
    c.begin(&s, Lookup::Resolve(SERVICE)).unwrap();
    c.step(&mut p, &s).unwrap();
    c.step(&mut p, &s).unwrap();
    p.updated();
    assert_eq!(
        s.run(c.finish(&mut p, &s)),
        Err(Error::Device(Fault::Revision))
    );
    assert!(c.domains().is_none());
    assert!(!c.pending());
    assert_eq!(s.run(c.lookup(&mut p, &s, SERVICE)).unwrap().len(), 8);
    assert_eq!(c.snapshot().unwrap().revision, Some(2));
}
#[test]
fn update_invalidates_cache_and_inflight_query() {
    let s = world();
    let mut records = [Domain::EMPTY; 1];
    let mut c = locator(&mut records);
    c.start(&s).unwrap();
    let mut p = registry(1, 1);
    assert_eq!(
        s.run(c.execute(&mut p, &s, Lookup::Subscribe(true))),
        Ok(Database::Subscribed(true))
    );
    assert!(c.subscribed() && p.subscribed);
    assert!(c.stop(&s).is_err());
    s.run(c.lookup(&mut p, &s, SERVICE)).unwrap();
    p.updated();
    assert_eq!(c.step(&mut p, &s), Ok(Discovery::Updated));
    assert!(c.take_updated());
    assert!(!c.take_updated());
    assert!(c.snapshot().is_none());
    p.inject(Peer::Update);
    assert_eq!(
        s.run(c.lookup(&mut p, &s, SERVICE)),
        Err(Error::Device(Fault::Revision))
    );
    assert!(c.take_updated());
    s.run(c.execute(&mut p, &s, Lookup::Subscribe(false)))
        .unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn publish_registration() {
    let s = world();
    let mut p = registry(0, 1);
    let mut records = [Domain::EMPTY];
    let mut c = locator(&mut records);
    c.start(&s).unwrap();
    let entries = [
        Entry {
            name: SERVICE,
            instance: 7,
            data: Some(0),
        },
        Entry {
            name: b"alt",
            instance: 8,
            data: None,
        },
    ];
    let operation = Lookup::Publish {
        domain: PATH,
        services: List::new(&entries).unwrap(),
    };
    assert_eq!(
        s.run(c.execute(&mut p, &s, operation)),
        Ok(Database::Published)
    );
    assert_eq!(s.run(c.lookup(&mut p, &s, SERVICE)).unwrap(), &[domain()]);
    assert_eq!(s.run(c.lookup(&mut p, &s, b"alt")).unwrap()[0].instance, 8);
    c.stop(&s).unwrap();
}
#[test]
fn truncated_and_oversized_domains() {
    let s = world();
    for fault in [Peer::Empty, Peer::Count] {
        let mut p = registry(5, 2);
        let mut records = [Domain::EMPTY; 8];
        let mut c = locator(&mut records);
        c.start(&s).unwrap();
        p.inject(fault);
        assert_eq!(
            s.run(c.lookup(&mut p, &s, SERVICE)),
            Err(Error::Device(Fault::Page))
        );
        assert!(c.domains().is_none());
    }
    let mut p = registry(5, 2);
    let mut records = [Domain::EMPTY; 4];
    let mut c = locator(&mut records);
    c.start(&s).unwrap();
    assert_eq!(
        s.run(c.lookup(&mut p, &s, SERVICE)),
        Err(Error::Invalid(Invalid::Capacity(5)))
    );
    p.inject(Peer::Short);
    assert!(matches!(
        s.run(c.lookup(&mut p, &s, SERVICE)),
        Err(Error::Device(Fault::Frame(_)))
    ));
    assert_eq!(c.state(), State::Failed);
    c.disconnect(&s);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn publication_retained_and_cancelled() {
    let s = world();
    let mut p = registry(2, 2);
    let mut records = [Domain::EMPTY; 3];
    let mut c = locator(&mut records);
    c.start(&s).unwrap();
    p.busy = 1;
    assert!(s.run_within(us(3), c.lookup(&mut p, &s, SERVICE)).is_none());
    c.cancel(&s).unwrap();
    assert_eq!(p.history.len(), 0);
    p.inject(Peer::Stale);
    assert!(s.run_within(us(3), c.lookup(&mut p, &s, SERVICE)).is_none());
    assert!(c.cancel(&s).is_err());
    s.run(c.finish(&mut p, &s)).unwrap();
    assert_eq!(p.history.len(), 1);
    p.inject(Peer::Reject(7));
    assert_eq!(
        s.run(c.execute(&mut p, &s, Lookup::Subscribe(true))),
        Err(Error::Device(Fault::Status(Status::failure(7))))
    );
    assert!(!c.subscribed());
    p.inject(Peer::Missing);
    assert!(matches!(
        s.run(c.lookup(&mut p, &s, SERVICE)),
        Err(Error::Timeout {
            waiting_for: Wait::Lookup,
            ..
        })
    ));
    assert!(c.pending());
    assert!(c.domains().is_none());
    c.disconnect(&s);
    assert!(!c.pending());
}
#[test]
fn sm8850_looks_up_for_five_seconds() {
    let s = world();
    let mut p = registry(1, 1);
    let mut records = [Domain::EMPTY; 1];
    let (tx, rx) = ([0; wire::MAX_REQUEST], [0; wire::MAX_RESPONSE]);
    let bound = Bound::new(Timeouts::SM8850.lookup.limit, ms(10));
    let mut c = Locator::new(tx, rx, &mut records, bound).unwrap();
    c.start(&s).unwrap();
    p.inject(Peer::Missing);
    let r = s.run(c.lookup(&mut p, &s, SERVICE));
    let Err(Error::Timeout { timeout, .. }) = r else {
        panic!("{r:?}")
    };
    assert_eq!(timeout.after, ms(5000));
}
#[test]
fn invalid_names_and_short_buffers() {
    let s = world();
    let mut records = [Domain::EMPTY; 1];
    let mut c = Locator::new([0; 8], [0; wire::MAX_RESPONSE], &mut records, fast().lookup).unwrap();
    c.start(&s).unwrap();
    assert_eq!(
        c.begin(&s, Lookup::Resolve(SERVICE)),
        Err(Error::Invalid(Invalid::Storage))
    );
    assert!(c.begin(&s, Lookup::Resolve(&[])).is_err());
    assert!(Name::new(&[1; 65]).is_err());
    assert!(Name::new(b"a\0").is_err());
    assert!(Name::new(&[1; 64]).is_ok());
    assert!(!c.pending());
    c.stop(&s).unwrap();
}
proptest! {
 #[test]
 fn page_progress(total in 0usize..35,width in 1usize..33){
 let s=world();
 let mut records=[Domain::EMPTY;35];
 let mut p=registry(total,width);
 let mut c=locator(&mut records);
 c.start(&s).unwrap();
 let rows=s.run(c.lookup(&mut p,&s,SERVICE)).unwrap();
 prop_assert_eq!(rows.len(),total);
 for (i,row) in rows.iter().enumerate(){
 prop_assert_eq!(row.instance,i as u32+1);
 prop_assert_eq!(row.data,Some(i as u32));
 }
 prop_assert_eq!(p.offsets.len(),total.div_ceil(width).max(1));
 for (i,&offset) in p.offsets.iter().enumerate(){prop_assert_eq!(offset as usize,i*width);}
 }
}
