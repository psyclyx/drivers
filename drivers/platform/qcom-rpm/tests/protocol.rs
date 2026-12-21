//! Command sequencing, sleep buffering, malformed and stale replies.
use hw::{Bound, time::ms};
use proptest::prelude::*;
use qcom_rpm::{
    Ack, Config, Controller, Error, Fault, Invalid, Rejection, SleepSlot, Version, Wait, wire,
};
use qcom_rpm_model::{CONFIG, Firmware, Request, reply};
use rpm::{Resource, Set, Value, Vote};
use sim::{DMA_BASE, FlatRegs, Sim};
const BUS: Resource = Resource::new(*b"busa", 1);
const RATE: Vote = Vote::word(u32::from_le_bytes(*b"KHz\0"), 19200);
const SLEEP: Config = Config {
    defer_sleep: true,
    ..CONFIG
};
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
#[test]
fn linux_frames() {
    assert_eq!(Version::from_tag(None), Ok(Version::V0));
    assert_eq!(Version::from_tag(Some(0x3172_6576)), Ok(Version::V1));
    assert!(Version::from_tag(Some(1)).is_err());
    let mut data = [0u8; 40];
    let len = wire::encode(Version::V0, 2, Set::Active, BUS, &[RATE], &mut data).unwrap();
    assert_eq!(len, 40);
    assert_eq!(&data[..8], b"req\0\x20\0\0\0");
    assert_eq!(&data[16..20], b"busa");
    assert_eq!(&data[28..32], b"KHz\0");
    let len = wire::encode(Version::V1, 2, Set::Sleep, BUS, &[RATE], &mut data).unwrap();
    assert_eq!(len, 28);
    assert_eq!(&data[..4], &[24, 0, 0, 1]);
    assert_eq!(&data[12..16], &[12, 0, 1, 16]);
    assert_eq!(wire::next(u32::MAX), 2);
}
#[test]
fn invalid_atomic() {
    let mut data = [0x55; 40];
    for bad in [&[][..], &[RATE, RATE][..]] {
        assert_eq!(
            wire::encode(Version::V0, 3, Set::Sleep, BUS, bad, &mut data),
            Err(Error::Invalid(Invalid::Fields))
        );
    }
    assert_eq!(
        wire::encode(Version::V0, 3, Set::Sleep, BUS, &[RATE], &mut data[..39]),
        Err(Error::Invalid(Invalid::Buffer))
    );
    assert_eq!(
        wire::encode(
            Version::V1,
            3,
            Set::Sleep,
            Resource { id: 4096, ..BUS },
            &[RATE],
            &mut data
        ),
        Err(Error::Invalid(Invalid::Resource))
    );
    assert_eq!(data, [0x55; 40]);
}
#[test]
fn async_ownership() {
    let s = sim();
    let mut buf = [0; 128];
    let mut ctl = Controller::<1>::new(CONFIG, &mut buf, &mut []).unwrap();
    let mut fw = Firmware {
        busy: 2,
        ..Firmware::default()
    };
    ctl.start(&s).unwrap();
    let id = ctl.begin(Set::Active, BUS, &[RATE]).unwrap();
    assert!(!ctl.submit(&mut fw).unwrap());
    assert_eq!(
        ctl.begin(Set::Active, BUS, &[RATE]),
        Err(Error::Invalid(Invalid::Busy))
    );
    ctl.cancel_unsent().unwrap();
    let other = ctl.begin(Set::Sleep, BUS, &[RATE]).unwrap();
    assert_ne!(id, other);
    assert!(!ctl.submit(&mut fw).unwrap());
    assert!(ctl.submit(&mut fw).unwrap());
    assert!(ctl.submit(&mut fw).unwrap());
    assert_eq!(fw.votes.sent.len(), 1);
    assert_eq!(ctl.cancel_unsent(), Err(Error::Invalid(Invalid::Busy)));
    fw.replies
        .push_front(reply(Version::V0, id, Some(Rejection::Missing)));
    assert!(!ctl.poll(&mut fw).unwrap());
    assert!(ctl.poll(&mut fw).unwrap());
    ctl.stop(&s).unwrap();
}
#[test]
fn bad_ack_and_nacks() {
    let s = sim();
    let mut buf = [0; 128];
    let mut ctl = Controller::<1>::new(CONFIG, &mut buf, &mut []).unwrap();
    let mut fw = Firmware::default();
    ctl.start(&s).unwrap();
    fw.reject = Some(Rejection::Missing);
    assert_eq!(
        s.run(ctl.write(&mut fw, &s, Set::Active, BUS, &[RATE])),
        Err(Error::Device(Fault::Missing))
    );
    assert_eq!(fw.votes.sent, []);
    fw.replies.push_back(vec![0; 8]);
    assert_eq!(
        s.run(ctl.write(&mut fw, &s, Set::Active, BUS, &[RATE])),
        Err(Error::Device(Fault::Reply))
    );
    assert!(ctl.outstanding().is_some());
    s.run(ctl.complete(&mut fw, &s)).unwrap();
    assert_eq!(fw.votes.sent.len(), 1);
    let ack = reply(Version::V1, 2, Some(Rejection::Code(5)));
    assert_eq!(
        Ack::decode(Version::V1, &ack).unwrap().rejection,
        Some(Rejection::Code(5))
    );
}
#[test]
fn coalesce_and_retry() {
    let s = sim();
    let mut buf = [0; 128];
    let mut table = [SleepSlot::<2>::EMPTY; 1];
    let cfg = Config {
        version: Version::V1,
        ..SLEEP
    };
    let mut ctl = Controller::new(cfg, &mut buf, &mut table).unwrap();
    let mut fw = Firmware::default();
    ctl.start(&s).unwrap();
    s.run(ctl.write(&mut fw, &s, Set::Sleep, BUS, &[RATE]))
        .unwrap();
    let new_rate = Vote::word(RATE.key, 64_000);
    s.run(ctl.write(&mut fw, &s, Set::Sleep, BUS, &[new_rate, Vote::wide(1, 2)]))
        .unwrap();
    let bad = [RATE, Vote::release(2)];
    assert_eq!(
        s.run(ctl.write(&mut fw, &s, Set::Sleep, BUS, &bad)),
        Err(Error::Invalid(Invalid::Sleep))
    );
    assert_eq!(
        s.run(ctl.write(&mut fw, &s, Set::Sleep, Resource { id: 2, ..BUS }, &[RATE])),
        Err(Error::Invalid(Invalid::Sleep))
    );
    assert_eq!(fw.votes.sent, []);
    assert_eq!(ctl.deferred(), 1);
    assert!(ctl.stop(&s).is_err());
    fw.reject = Some(Rejection::Code(12));
    assert_eq!(
        s.run(ctl.flush(&mut fw, &s)),
        Err(Error::Device(Fault::Rejected(12)))
    );
    assert_eq!(ctl.deferred(), 1);
    s.run(ctl.flush(&mut fw, &s)).unwrap();
    assert_eq!(ctl.deferred(), 0);
    assert_eq!(
        fw.votes.get(Set::Sleep, BUS, RATE.key),
        Some(new_rate.value)
    );
    assert_eq!(fw.votes.get(Set::Sleep, BUS, 1), Some(Value::Wide(2)));
}
#[test]
fn late_suspend() {
    use rpm::sleep::Votes;
    let s = sim();
    let mut buf = [0; 128];
    let mut table = [SleepSlot::<1>::EMPTY; 2];
    let mut ctl = Controller::new(SLEEP, &mut buf, &mut table).unwrap();
    let mut fw = Firmware::default();
    ctl.start(&s).unwrap();
    for id in 0..2 {
        s.run(ctl.write(&mut fw, &s, Set::Sleep, Resource { id, ..BUS }, &[RATE]))
            .unwrap();
    }
    fw.busy = 1;
    {
        let mut bus = ctl.bus(&mut fw);
        assert!(bus.available());
        assert!(bus.dirty());
        assert_eq!(bus.flush(1), Ok(2));
        assert_eq!(bus.flush(1), Ok(1));
        assert_eq!(bus.flush(1), Ok(0));
        assert!(!bus.dirty());
    }
    assert!(ctl.drain(&mut fw).unwrap().is_some());
    assert_eq!(fw.replies.len(), 1);
    s.run(ctl.write(&mut fw, &s, Set::Active, BUS, &[RATE]))
        .unwrap();
    assert!(fw.replies.is_empty());
}
#[test]
fn timeouts_removal_and_restart() {
    let s = sim();
    let mut buf = [0; 128];
    let mut cfg = CONFIG;
    cfg.timeouts.reply = Bound::new(ms(5), ms(1));
    cfg.timeouts.send = cfg.timeouts.reply;
    let mut ctl = Controller::<1>::new(cfg, &mut buf, &mut []).unwrap();
    let mut fw = Firmware::default();
    ctl.start(&s).unwrap();
    fw.busy = 20;
    assert!(matches!(
        s.run(ctl.write(&mut fw, &s, Set::Active, BUS, &[RATE])),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    fw.busy = 0;
    fw.silent = true;
    assert!(matches!(
        s.run(ctl.complete(&mut fw, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    fw.gone = true;
    assert_eq!(s.run(ctl.complete(&mut fw, &s)), Err(Error::Gone));
    ctl.after_reset(&s);
    ctl.start(&s).unwrap();
    assert_eq!(ctl.outstanding(), None);
}
#[test]
fn cancellation() {
    let s = sim();
    let mut buf = [0; 128];
    let mut table = [SleepSlot::<1>::EMPTY; 1];
    let mut ctl = Controller::new(SLEEP, &mut buf, &mut table).unwrap();
    let mut fw = Firmware::default();
    ctl.start(&s).unwrap();
    s.run(ctl.write(&mut fw, &s, Set::Sleep, BUS, &[RATE]))
        .unwrap();
    fw.silent = true;
    assert!(s.run_within(ms(10), ctl.flush(&mut fw, &s)).is_none());
    assert_eq!(ctl.deferred(), 1);
    let id = ctl.outstanding().unwrap();
    assert!(!rpm::sleep::Votes::available(&ctl.bus(&mut fw)));
    fw.replies.push_back(reply(Version::V0, id, None));
    s.run(ctl.complete(&mut fw, &s)).unwrap();
    assert_eq!(ctl.deferred(), 0);
    assert_eq!(fw.votes.sent.len(), 1);
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut buf = [0; 128];
    let mut table = [SleepSlot::<4>::EMPTY; 2];
    let mut ctl = Controller::new(SLEEP, &mut buf, &mut table).unwrap();
    let mut fw = Firmware::default();
    {
        let f = ctl.write(&mut fw, &h, Set::Active, BUS, &[RATE]);
        hw::testing::assert_send(&f);
        println!("write {}", size_of_val(&f));
    }
    {
        let f = ctl.complete(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("complete {}", size_of_val(&f));
    }
    {
        let f = ctl.flush(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn packet_fields(id in 2u32..u32::MAX,kind in any::<u32>(),instance in 0u32..=4095,key in any::<u32>(),value in any::<u64>(),sleep in any::<bool>(),v1 in any::<bool>()){
let r=Resource{kind,id:instance};let set=if sleep{Set::Sleep}else{Set::Active};
let version=if v1{Version::V1}else{Version::V0};
let votes=[Vote::wide(key,value),Vote::release(!key)];
let mut data=[0;128];
let n=wire::encode(version,id,set,r,&votes,&mut data).unwrap();
let decoded=Request::decode(&data[..n]).unwrap();
prop_assert_eq!((decoded.version,decoded.id,decoded.resource,decoded.set),(version,id,r,set));
prop_assert_eq!(decoded.fields.as_slice(),&votes);
let ack=reply(version,id,None);
prop_assert_eq!(Ack::decode(version,&ack),Ok(Ack{id,rejection:None}));
}
#[test]
fn arbitrary_ack(data in prop::collection::vec(any::<u8>(),0..160)){
for v in [Version::V0,Version::V1]{if let Ok(ack)=Ack::decode(v,&data){prop_assert!(ack.id>=2);}}
}
}
