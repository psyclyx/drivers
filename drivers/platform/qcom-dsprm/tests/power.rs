//! ADSP vote ownership and SMEM stability.
mod common;
use common::{config, fast, world};
use hw::{BusAddr, NopHal, dma::HostDma, time::us};
use ipc::qmi::State;
use ipc_model::Queue;
use proptest::prelude::*;
use qcom_dsprm::{
    Change, Command, Controller, Error, Fault, Invalid, Profile, Unsupported, Votes, Wait,
    stats::{self, Power},
    wire::{Latency, Message},
};
use qcom_dsprm_model::{Fault as Peer, Host, Model, feature, inbound};
use qmi::{Header, Status, pgs};

#[test]
fn aggregate_counts_and_rollback() {
    let s = world();
    let mut p = Model::power();
    let mut votes = Votes::new(fast().vote).unwrap();
    assert_eq!(
        votes.begin(&s, Change::Release),
        Err(Error::Invalid(Invalid::Count))
    );
    p.inject(Peer::Stale);
    for expected in [1, 2, 3] {
        assert_eq!(
            s.run(votes.adjust(&mut p, &s, Change::Acquire)),
            Ok(expected)
        );
    }
    assert!(p.voted);
    assert_eq!(p.received.len(), 1);
    for expected in [2, 1] {
        assert_eq!(
            s.run(votes.adjust(&mut p, &s, Change::Release)),
            Ok(expected)
        );
    }
    p.inject(Peer::Reject(9));
    assert_eq!(
        s.run(votes.adjust(&mut p, &s, Change::Release)),
        Err(Error::Device(Fault::Vote(Status::failure(9))))
    );
    assert_eq!(votes.count(), 1);
    assert!(p.voted);
    assert_eq!(s.run(votes.adjust(&mut p, &s, Change::Release)), Ok(0));
    assert!(!p.voted);
    assert_eq!(p.received.len(), 3);
}
#[test]
fn vote_held_after_timeout() {
    let s = world();
    let mut p = Model::power();
    let mut votes = Votes::new(fast().vote).unwrap();
    p.busy(2);
    assert!(votes.begin(&s, Change::Acquire).unwrap());
    assert!(s.run_within(us(5), votes.finish(&mut p, &s)).is_none());
    votes.cancel(&s).unwrap();
    p.inject(Peer::Missing);
    let result = s.run(votes.adjust(&mut p, &s, Change::Acquire));
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Vote,
            ..
        })
    ));
    assert_eq!(votes.target(), Some(1));
    assert_eq!(votes.state(), State::Waiting);
    assert_eq!(votes.count(), 0);
    assert!(votes.begin(&s, Change::Acquire).is_err());
    assert!(votes.cancel(&s).is_err());
    let header = Header::parse(&p.received[0]).unwrap().0;
    let mut reply = vec![0; pgs::REPLY];
    pgs::respond(&mut reply, header, Status::OK).unwrap();
    p.queue.push_back(reply);
    assert_eq!(s.run(votes.finish(&mut p, &s)), Ok(1));
    assert_eq!(p.received.len(), 1);
    p.vanish();
    assert_eq!(
        s.run(votes.adjust(&mut p, &s, Change::Release)),
        Err(Error::Gone)
    );
    assert_eq!(votes.state(), State::Failed);
    votes.reset(&s);
    assert_eq!(votes.state(), State::Idle);
    assert_eq!(votes.count(), 0);
}
#[test]
fn complete_power_record_and_boundaries() {
    let src = Power {
        version: 1,
        clocks: core::array::from_fn(|i| i as u32),
        active: [u32::MAX; 8],
        collapse: 4,
        island: 5,
    };
    let mut record = [0; stats::BYTES + 12];
    record[..4].copy_from_slice(&0x100c_0002u32.to_le_bytes());
    record[12..].copy_from_slice(&feature(src));
    assert_eq!(Power::find(&record), Ok(src));
    for n in 0..record.len() {
        assert!(Power::find(&record[..n]).is_err());
    }
    assert_eq!(
        Power::find(&[0u8; 32]),
        Err(Error::Unsupported(Unsupported::Stats))
    );
    assert_eq!(
        Power::find(&[1u8, 0, 0, 0x10]),
        Err(Error::Device(Fault::Stats))
    );
    assert_eq!(
        Power::find(&[1u8, 0, 4, 0x30]),
        Err(Error::Device(Fault::Stats))
    );
}
#[test]
fn future_sizes_and_send() {
    let h = NopHal;
    let mut host = Host::default();
    let mut p = Queue::new(1, 512);
    let mut c = Controller::new(config(), Profile::EMPTY).unwrap();
    let mut power = Votes::new(fast().vote).unwrap();
    let item = HostDma::new([0; stats::BYTES], BusAddr(0));
    {
        let f = c.start(&mut p, &h, &mut host);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.execute(&mut p, &h, &mut host, Command::Activity(true));
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut p, &h, &mut host);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = power.adjust(&mut p, &h, Change::Acquire);
        hw::testing::assert_send(&f);
        println!("adjust {}", size_of_val(&f));
    }
    {
        let f = power.finish(&mut p, &h);
        hw::testing::assert_send(&f);
        println!("vote {}", size_of_val(&f));
    }
    {
        let f = stats::read(&h, &item, fast().stats);
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn timestamp_round_trip(end in any::<u64>(),now in any::<u64>()){
 let msg=Message::Latency(Latency::Enable(end));
 prop_assert_eq!(Message::parse(&inbound(msg)),Ok(msg));
 let expected=now<end&&end-now<15_000;
 prop_assert_eq!(config().qos.unwrap().check(now,end).is_some(),expected);
 }
 #[test]
 fn arbitrary_messages(bytes in proptest::collection::vec(any::<u8>(),0..160)){
 if let Ok(message)=Message::parse(&bytes){prop_assert_eq!(Message::parse(&inbound(message)),Ok(message));}
 if let Ok(power)=Power::find(&bytes[..]){prop_assert_eq!(Power::find(&feature(power)),Ok(power));}
 }
}

#[test]
fn local_refcount_increment_still_checks_the_live_vote() {
    let s = world();
    let mut p = ipc_model::Boot::new(Model::power(), 7);
    let mut votes = Votes::new(fast().vote).unwrap();
    assert_eq!(s.run(votes.adjust(&mut p, &s, Change::Acquire)), Ok(1));
    assert!(p.port.voted);
    let mut new = ipc_model::Boot::new(Model::power(), 8);
    assert_eq!(
        s.run(votes.adjust(&mut new, &s, Change::Acquire)),
        Err(Error::Gone)
    );
    assert_eq!(votes.state(), State::Failed);
    assert_eq!(votes.count(), 1);
    assert_eq!(new.port.received.len(), 0);
    votes.reset(&s);
    assert_eq!(s.run(votes.adjust(&mut new, &s, Change::Acquire)), Ok(1));
    assert!(new.port.voted);
    assert_eq!(s.run(votes.adjust(&mut new, &s, Change::Release)), Ok(0));
}
