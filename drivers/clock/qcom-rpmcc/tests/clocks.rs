//! Paired RPM clock votes, boot handoff and partial failures.
use clock::{Demand, Manager, Provider};
use proptest::prelude::*;
use qcom_rpmcc::{
    Clock, Config, Controller, Error, Fault, Invalid, Output, State, Votes,
    clocks::{RATE, SCALING, SWEN},
};
use qcom_rpmcc_model::Model;
use rpm::{Resource, Set};
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> (Sim<FlatRegs>, Controller, Model) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Controller::new(Config::LINUX),
        Model::default(),
    )
}
#[test]
fn holi_bindings() {
    let count = (0..=113).filter(|&id| Output::decode(id).is_ok()).count();
    assert_eq!(count, 33);
    assert_eq!(Clock::Rf5.key(), SWEN);
    assert_eq!(
        Clock::Rf5.resource(),
        Resource {
            kind: 0x676b_6c63,
            id: 6
        }
    );
    assert_eq!(
        Clock::Cnoc.resource(),
        Resource {
            kind: 0x316b_6c63,
            id: 1
        }
    );
    assert_eq!(
        Clock::Mmnrt.resource(),
        Resource {
            kind: 0x6978_6d6d,
            id: 0
        }
    );
    assert_eq!(Clock::Pka.resource().kind, 0x0061_6b70);
    assert_eq!(Clock::Bimc.key(), RATE);
    for (i, c) in Clock::ALL.into_iter().enumerate() {
        assert!(
            !Clock::ALL[..i]
                .iter()
                .any(|other| other.resource() == c.resource())
        );
        assert_eq!(Output::decode(c.id()).unwrap().clock, c);
    }
}
#[test]
fn full_handoff() {
    let (s, _, mut b) = world();
    let mut c = Controller::new(Config {
        handoff: true,
        ..Config::LINUX
    });
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(b.backend.sent[0].resource, Clock::Bimc.resource());
    assert_eq!(b.vote_for(Clock::Bimc, Set::Active), i32::MAX as u32);
    assert_eq!(b.vote_for(Clock::Qdss, Set::Sleep), 1);
    assert_eq!(b.vote_for(Clock::BimcLog, Set::Active), 0);
    assert!(b.scaling(Set::Active) && b.scaling(Set::Sleep));
    s.run(c.sync(&mut b, &s)).unwrap();
    for clock in Clock::ALL {
        let active = match clock {
            Clock::Xo => 1,
            Clock::Cnoc | Clock::Snoc | Clock::Qup => 19200,
            _ => 0,
        };
        assert_eq!(c.votes(clock), Votes { active, sleep: 0 });
    }
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn pair_and_cache() {
    let (s, mut c, mut b) = world();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(b.backend.sent[1].resource, SCALING);
    s.run(c.sync(&mut b, &s)).unwrap();
    let rate = Demand::Rate;
    for (id, d) in [(4, rate(50_000_000)), (5, rate(88_000_800))] {
        s.run(c.set(&mut b, &s, id, d)).unwrap();
    }
    assert_eq!(
        c.votes(Clock::Snoc),
        Votes {
            active: 88001,
            sleep: 50000
        }
    );
    let before = b.backend.sent.len();
    s.run(c.set(&mut b, &s, 5, rate(88_000_200))).unwrap();
    assert_eq!(b.backend.sent.len(), before);
    s.run(c.set(&mut b, &s, 5, Demand::Off)).unwrap();
    assert_eq!(b.vote_for(Clock::Snoc, Set::Active), 50000);
    s.run(c.set(&mut b, &s, 4, Demand::Off)).unwrap();
    assert_eq!(b.vote_for(Clock::Snoc, Set::Active), 19200);
}
#[test]
fn shared_users() {
    let (s, mut c, mut b) = world();
    s.run(c.start(&mut b, &s)).unwrap();
    let mut clients = Manager::<u16, 3>::new();
    for (client, id, d) in [
        (0, 6, Demand::Rate(200_000_000)),
        (1, 6, Demand::Rate(400_000_000)),
        (2, 7, Demand::Rate(600_000_000)),
    ] {
        s.run(clients.port(&mut c, client).request(&mut b, &s, id, d))
            .unwrap();
    }
    s.run(c.sync(&mut b, &s)).unwrap();
    assert_eq!(
        c.votes(Clock::Bimc),
        Votes {
            active: 600_000,
            sleep: 400_000
        }
    );
    s.run(clients.port(&mut c, 1).request(&mut b, &s, 6, Demand::Off))
        .unwrap();
    assert_eq!(b.vote_for(Clock::Bimc, Set::Sleep), 200_000);
}
#[test]
fn partial_pair() {
    let (s, mut c, mut b) = world();
    s.run(c.start(&mut b, &s)).unwrap();
    b.backend.fail = Some((b.backend.sent.len() + 1, hw::Kind::Device));
    assert_eq!(
        s.run(c.set(&mut b, &s, 96, Demand::Gate)),
        Err(Error::Device(Fault::Rpm(hw::Kind::Device)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.requested(96), Ok(Demand::Off));
    assert_eq!(
        c.votes(Clock::LnBb2),
        Votes {
            active: 1,
            sleep: 0
        }
    );
    s.run(c.restore(&mut b, &s)).unwrap();
    assert_eq!(b.vote_for(Clock::LnBb2, Set::Active), 0);
    assert_eq!(
        s.run(c.set(&mut b, &s, 96, Demand::Rate(1))),
        Err(Error::Invalid(Invalid::Rate))
    );
    assert_eq!(
        s.run(c.set(&mut b, &s, 113, Demand::Gate)),
        Err(Error::Invalid(Invalid::Id(113)))
    );
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut b = Model::default();
    let mut c = Controller::new(Config::LINUX);
    {
        let f = c.start(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.set(&mut b, &h, 4, Demand::Rate(88_000_000));
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = c.sync(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("sync {}", size_of_val(&f));
    }
    {
        let f = c.restore(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn hz(normal in 1u64..=4_294_967_295_000,active in 1u64..=4_294_967_295_000){
let votes=Clock::Snoc.votes(Demand::Rate(normal),Demand::Rate(active)).unwrap();
prop_assert_eq!(u64::from(votes.active),normal.max(active).div_ceil(1000));
prop_assert_eq!(u64::from(votes.sleep),normal.div_ceil(1000));
}
}
