//! Transaction boundaries, replay and GPIO electrical behavior.
use google_tbn::{
    Config, Controller, Demand, Error, Event, Fault, Gesture, Invalid, Owner, Request, Response,
    State, Step, Timeouts, User, Wait,
};
use google_tbn_model::{Fault as Inject, Model, Pair};
use hw::{
    Bound, Kind, NopHal,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> (Sim<FlatRegs>, Controller, User, Model) {
    let bound = Bound::new(ms(4), ms(1));
    let cfg = Config {
        capacity: 4,
        timeouts: Timeouts {
            publication: bound,
            request: bound,
            release: bound,
        },
    };
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(cfg).unwrap();
    let a = c.register().unwrap();
    let fw = Model::new(Owner::Hub);
    (s, c, a, fw)
}
const WAKE: Gesture = Gesture {
    id: 5,
    status: 0,
    x: 180,
    y: 60,
    major: 16,
    minor: 9,
    angle: -20,
};
#[test]
fn two_users_handoff_and_stale_registration() {
    let (s, mut c, a, mut fw) = world();
    let b = c.register().unwrap();
    c.handoff(&s, Owner::Host).unwrap();
    fw.owner = Owner::Host;
    assert_eq!(c.requested(), 3);
    let mut bus = 0;
    *c.access(a, &mut bus).unwrap() = 7;
    assert_eq!(*c.access(b, &mut bus).unwrap(), 7);
    assert_eq!(c.unregister(a), Err(Error::Invalid(Invalid::Busy)));
    let grant = s
        .run(c.change(&mut fw, &s, Demand::Release(a), |_| panic!()))
        .unwrap();
    assert!(!grant.negotiated);
    assert!(c.access(a, &mut bus).is_err());
    assert_eq!(c.requested(), b.mask());
    c.unregister(a).unwrap();
    let again = c.register().unwrap();
    assert_eq!(again.index(), a.index());
    assert_ne!(again, a);
    assert_eq!(
        c.begin(&s, Demand::Acquire(a)),
        Err(Error::Invalid(Invalid::User))
    );
    assert_eq!(fw.requests.len(), 0);
    s.run(c.change(&mut fw, &s, Demand::Release(b), |_| panic!()))
        .unwrap();
    assert_eq!(c.owner(), Some(Owner::Hub));
    assert_eq!(fw.requests.len(), 1);
    s.run(c.change(&mut fw, &s, Demand::Acquire(again), |_| panic!()))
        .unwrap();
    assert_eq!(c.requested(), 1);
    c.access(again, &mut bus).unwrap();
    assert!(c.stop(&s).is_err());
    s.run(c.change(&mut fw, &s, Demand::Release(again), |_| panic!()))
        .unwrap();
    c.unregister(again).unwrap();
    c.unregister(b).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn gesture_during_negotiation_and_idle() {
    let (s, mut c, a, mut fw) = world();
    fw.gesture(WAKE);
    assert_eq!(c.poll(&mut fw, &s), Ok(Some(WAKE)));
    fw.busy = 1;
    fw.latency = 1;
    fw.gesture(WAKE);
    fw.inject(Inject::Operation);
    let mut seen = Vec::new();
    let grant = s
        .run(c.change(&mut fw, &s, Demand::Acquire(a), |g| seen.push(g)))
        .unwrap();
    assert!(grant.negotiated && grant.woke);
    assert_eq!(seen, [WAKE]);
    assert_eq!(fw.deliveries.len(), 4);
    assert_eq!(Event::parse(&fw.deliveries[1]), Ok(Event::Gesture(WAKE)));
    assert!(
        matches!(Event::parse(&fw.deliveries[2]), Ok(Event::Response(r)) if r.request.id==fw.requests[0].id && r.request.owner!=fw.requests[0].owner)
    );
    fw.inject(Inject::Stale);
    s.run(c.change(&mut fw, &s, Demand::Release(a), |_| panic!()))
        .unwrap();
    assert_eq!(fw.deliveries.len(), 6);
    assert!(
        matches!(Event::parse(&fw.deliveries[4]), Ok(Event::Response(r)) if r.request.id!=fw.requests[1].id)
    );
    assert_eq!(c.owner(), Some(Owner::Hub));
    assert_eq!(
        fw.requests[1],
        Request {
            id: 2,
            owner: Owner::Hub
        }
    );
    fw.post(Event::Response(Response {
        request: fw.requests[0],
        status: 0,
        woke: true,
    }));
    assert_eq!(c.poll(&mut fw, &s), Ok(None));
    assert_eq!(fw.deliveries.len(), 7);
    assert_eq!(c.owner(), Some(Owner::Hub));
}
#[test]
fn rejection_retains_prior_claims() {
    let (s, mut c, a, mut fw) = world();
    c.handoff(&s, Owner::Hub).unwrap();
    for (demand, previous) in [
        (Demand::Acquire(a), Owner::Hub),
        (Demand::Release(a), Owner::Host),
    ] {
        fw.inject(Inject::Reject(-16));
        assert_eq!(
            s.run(c.change(&mut fw, &s, demand, |_| panic!())),
            Err(Error::Device(Fault::Rejected(-16)))
        );
        assert_eq!(c.owner(), Some(previous));
        assert_eq!(fw.owner, previous);
        assert_eq!(c.access(a, &mut ()).is_ok(), previous == Owner::Host);
        s.run(c.change(&mut fw, &s, demand, |_| panic!())).unwrap();
    }
    assert_eq!(fw.requests.len(), 4);
    let statuses: Vec<_> = fw
        .deliveries
        .iter()
        .map(|packet| match Event::parse(packet).unwrap() {
            Event::Response(r) => r.status,
            _ => panic!(),
        })
        .collect();
    assert_eq!(statuses, [-16, 0, -16, 0]);
}
#[test]
fn deadlines_before_and_after_publication() {
    let (s, mut c, a, mut fw) = world();
    c.handoff(&s, Owner::Hub).unwrap();
    fw.busy = 20;
    let e = s
        .run_within(
            ms(6),
            c.change(&mut fw, &s, Demand::Acquire(a), |_| panic!()),
        )
        .unwrap();
    assert!(matches!(
        e,
        Err(Error::Timeout {
            waiting_for: Wait::Publication,
            ..
        })
    ));
    assert_eq!(c.owner(), Some(Owner::Hub));
    assert_eq!(fw.requests.len(), 0);
    fw.busy = 0;
    fw.inject(Inject::Missing);
    let e = s
        .run_within(
            ms(6),
            c.change(&mut fw, &s, Demand::Acquire(a), |_| panic!()),
        )
        .unwrap();
    assert!(matches!(
        e,
        Err(Error::Timeout {
            waiting_for: Wait::Request,
            ..
        })
    ));
    assert_eq!(fw.owner, Owner::Host);
    assert_eq!(c.owner(), None);
    assert_eq!(c.state(), State::Lost);
    assert!(c.access(a, &mut ()).is_err());
    assert!(c.begin(&s, Demand::Acquire(a)).is_err());
    s.run(c.change(&mut fw, &s, Demand::Replay, |_| panic!()))
        .unwrap();
    assert_eq!(fw.owner, Owner::Hub);
    assert_eq!(c.requested(), 0);
}
#[test]
fn resume_cancelled_wait_without_republication() {
    let (s, mut c, a, mut fw) = world();
    fw.latency = 3;
    assert!(
        s.run_within(
            us(300),
            c.change(&mut fw, &s, Demand::Acquire(a), |_| panic!())
        )
        .is_none()
    );
    assert_eq!(c.state(), State::Waiting);
    assert_eq!(c.pending(), Some(fw.requests[0]));
    assert!(c.access(a, &mut ()).is_err());
    assert!(c.poll(&mut fw, &s).is_err());
    assert!(c.register().is_err());
    s.run(c.finish(&mut fw, &s, |_| panic!())).unwrap();
    assert_eq!(fw.requests.len(), 1);
    c.begin(&s, Demand::Release(a)).unwrap();
    c.abort(&s).unwrap();
    assert_eq!(c.owner(), Some(Owner::Host));
    c.begin(&s, Demand::Release(a)).unwrap();
    assert_eq!(c.step(&mut fw, &s), Ok(Step::Published));
    c.abort(&s).unwrap();
    assert_eq!(c.state(), State::Lost);
    fw.latency = 0;
    s.run(c.change(&mut fw, &s, Demand::Replay, |_| panic!()))
        .unwrap();
    assert_eq!(fw.owner, Owner::Host);
    assert_eq!(fw.deliveries.len(), 3);
    assert!(
        matches!(Event::parse(&fw.deliveries[1]), Ok(Event::Response(r)) if r.request.owner==Owner::Hub)
    );
    assert_eq!(c.owner(), Some(Owner::Host));
}
#[test]
fn reset_interrupts_release_and_replays_host_claim() {
    let (s, mut c, a, mut fw) = world();
    s.run(c.change(&mut fw, &s, Demand::Acquire(a), |_| panic!()))
        .unwrap();
    fw.inject(Inject::Reset);
    assert_eq!(
        s.run(c.change(&mut fw, &s, Demand::Release(a), |_| panic!())),
        Err(Error::Device(Fault::Reset))
    );
    assert_eq!(c.requested(), a.mask());
    assert_eq!(fw.owner, Owner::Hub);
    assert!(c.access(a, &mut ()).is_err());
    s.run(c.change(&mut fw, &s, Demand::Replay, |_| panic!()))
        .unwrap();
    assert_eq!(fw.owner, Owner::Host);
    c.access(a, &mut ()).unwrap();
    fw.reset();
    assert_eq!(c.poll(&mut fw, &s), Err(Error::Device(Fault::Reset)));
    assert_eq!(c.state(), State::Lost);
    assert_eq!(
        fw.deliveries
            .iter()
            .filter(|v| matches!(Event::parse(v), Ok(Event::Reset(..))))
            .count(),
        2
    );
    fw.inject(Inject::Length);
    assert_eq!(
        s.run(c.change(&mut fw, &s, Demand::Replay, |_| panic!())),
        Err(Error::Device(Fault::Length(12)))
    );
    assert_eq!(c.state(), State::Lost);
    s.run(c.change(&mut fw, &s, Demand::Replay, |_| panic!()))
        .unwrap();
}
#[test]
fn removal_at_every_publication_and_reply() {
    for n in 1..=4 {
        let (s, mut c, a, mut fw) = world();
        fw.vanish_at(n);
        let r = s
            .run_within(ms(10), async {
                c.change(&mut fw, &s, Demand::Acquire(a), |_| panic!())
                    .await?;
                c.change(&mut fw, &s, Demand::Release(a), |_| panic!())
                    .await
            })
            .unwrap();
        assert_eq!(r, Err(Error::Gone));
        assert_eq!(fw.accesses, n);
        assert_eq!(c.state(), State::Lost);
        assert!(c.access(a, &mut ()).is_err());
    }
}
#[test]
fn gpio_levels_are_qualified_before_ownership() {
    for out in [true, false] {
        for input in [true, false] {
            let (s, mut c, a, _) = world();
            let mut pins = Pair::new(Owner::Hub, out, input);
            pins.hold = true;
            c.begin(&s, Demand::Acquire(a)).unwrap();
            assert_eq!(c.step(&mut pins.pins(), &s), Ok(Step::Published));
            assert_eq!(pins.driven, [out]);
            assert_eq!(c.step(&mut pins.pins(), &s), Ok(Step::Blocked));
            assert!(c.access(a, &mut ()).is_err());
            pins.respond();
            s.run(c.finish(&mut pins.pins(), &s, |_| panic!())).unwrap();
            c.access(a, &mut ()).unwrap();
            let result = s.run(c.change(&mut pins.pins(), &s, Demand::Release(a), |_| panic!()));
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Release,
                    ..
                })
            ));
            assert_eq!(pins.driven, [out, !out]);
            pins.fault = Some(Kind::Gone);
            assert_eq!(
                s.run(c.change(&mut pins.pins(), &s, Demand::Replay, |_| panic!())),
                Err(Error::Gone)
            );
        }
    }
}
#[test]
fn registration_limit_and_full_width_mask() {
    for n in [0, 33, 255] {
        assert!(
            Controller::new(Config {
                capacity: n,
                ..Config::LINUX
            })
            .is_err()
        );
    }
    let mut c = Controller::new(Config {
        capacity: 32,
        ..Config::LINUX
    })
    .unwrap();
    for i in 0..32 {
        assert_eq!(c.register().unwrap().index(), i);
    }
    assert_eq!(c.registered(), u32::MAX);
    assert_eq!(c.register(), Err(Error::Invalid(Invalid::Full)));
}
#[test]
fn future_sizes_and_send() {
    let h = NopHal;
    let mut c = Controller::new(Config::LINUX).unwrap();
    let a = c.register().unwrap();
    let mut queue = ipc_model::Queue::new(2, 64);
    let mut pair = Pair::new(Owner::Hub, false, false);
    let mut pins = pair.pins();
    {
        let f = c.change(&mut queue, &h, Demand::Acquire(a), |_| {});
        hw::testing::assert_send(&f);
        println!("packet {}", size_of_val(&f));
    }
    {
        let f = c.change(&mut pins, &h, Demand::Release(a), |_| {});
        hw::testing::assert_send(&f);
        println!("gpio {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut queue, &h, |_| {});
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn requests_match_mask(ops in prop::collection::vec((0_usize..4,any::<bool>()),1..100)){
        let (s,mut c,a,mut fw)=world();
        let users=[a,c.register().unwrap(),c.register().unwrap(),c.register().unwrap()];
        c.handoff(&s,Owner::Hub).unwrap();
        let mut mask=0_u32;
        let mut transitions=0;
        for (i,take) in ops{
            let demand=if take{Demand::Acquire(users[i])}else{Demand::Release(users[i])};
            let old=mask;
            if take{mask|=1<<i;}else{mask&=!(1<<i);}
            if (old==0)!=(mask==0){transitions+=1;}
            let grant=s.run(c.change(&mut fw,&s,demand,|_|panic!())).unwrap();
            prop_assert_eq!(grant.owner,if mask==0{Owner::Hub}else{Owner::Host});
            prop_assert_eq!(fw.owner,grant.owner);
            prop_assert_eq!(c.requested(),mask);
            prop_assert_eq!(fw.requests.len(),transitions);
            for user in users{
                prop_assert_eq!(c.access(user,&mut ()).is_ok(),mask&user.mask()!=0);
            }
        }
    }
}

#[test]
fn replacement_before_ack_or_bus_access_preserves_only_committed_users() {
    for publish in [false, true] {
        let (s, mut c, a, mut fw) = world();
        let b = c.register().unwrap();
        {
            let mut old = ipc_model::Boot::new(&mut fw, u64::MAX);
            s.run(c.change(&mut old, &s, Demand::Acquire(a), |_| panic!()))
                .unwrap();
            *c.access_on(&old, &s, a, &mut 0).unwrap() = 3;
            if publish {
                assert_eq!(c.begin_on(&old, &s, Demand::Release(a)).unwrap(), None);
                assert_eq!(c.step(&mut old, &s).unwrap(), Step::Published);
            }
        }
        let mut fresh = ipc_model::Boot::new(Model::new(Owner::Hub), 0);
        if publish {
            assert_eq!(c.step(&mut fresh, &s), Err(Error::Device(Fault::Reset)));
        } else {
            assert_eq!(
                c.access_on(&fresh, &s, a, &mut 1),
                Err(Error::Device(Fault::Reset))
            );
        }
        assert_eq!(c.state(), State::Lost);
        assert_eq!(c.pending(), None);
        assert_eq!(c.requested(), a.mask());
        assert_eq!(fresh.port.requests.len(), 0);
        assert!(c.access(a, &mut ()).is_err());
        s.run(c.change(&mut fresh, &s, Demand::Replay, |_| panic!()))
            .unwrap();
        assert_eq!(fresh.port.requests.len(), 1);
        let mut legacy = Model::new(Owner::Host);
        assert_eq!(
            s.run(c.change(&mut legacy, &s, Demand::Acquire(b), |_| panic!())),
            Err(Error::Device(Fault::Reset))
        );
        assert_eq!(c.requested(), a.mask());
        assert_eq!(legacy.requests.len(), 0);
    }
}
