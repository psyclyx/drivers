//! Ordered power-up, shared pin ownership, replay and rollback.
use google_lwis::platform::power::{Power, Resource, Sequence, Step};
use google_lwis_model::platform::Services;
const R: [Resource; 8] = [
    Resource::Runtime(1),
    Resource::Clock(2),
    Resource::Regulator {
        id: 9,
        uv: Some(1_200_000),
    },
    Resource::Gpio(7),
    Resource::Pins(4),
    Resource::Gpio(5),
    Resource::Phy(2),
    Resource::Clock(3),
];
const PROGRAMS: [Sequence<'static>; 2] = [
    Sequence {
        up: &[
            Step::new(0),
            Step::new(1),
            Step::new(2).settle(5),
            Step::new(3).settle(2),
            Step::new(4),
            Step::new(5).pulse().settle(3),
            Step::new(6),
        ],
        down: &[
            Step::new(6),
            Step::new(4),
            Step::new(5),
            Step::new(3),
            Step::new(2),
            Step::new(1),
            Step::new(0),
        ],
    },
    Sequence {
        up: &[
            Step::new(0),
            Step::new(7),
            Step::new(2).settle(5),
            Step::new(3).settle(2),
            Step::new(4),
        ],
        down: &[
            Step::new(4),
            Step::new(3),
            Step::new(2),
            Step::new(7),
            Step::new(0),
        ],
    },
];
use google_lwis::{Error, Fault, Invalid, platform::power::Phase};
use google_lwis_model::platform::{Call, Fault as Injection};
use hw::{
    Instant, Kind,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};

fn setup() -> (Sim<FlatRegs>, Services) {
    (Sim::new(FlatRegs::new(0), DMA_BASE), Services::default())
}

#[test]
fn two_clients_two_devices_enable_shared_resources_once() {
    let (s, mut services) = setup();
    let mut bits = [0; 10];
    let mut p = Power::new(&R, &PROGRAMS, &mut bits).unwrap();
    s.run(p.acquire(&mut services, &s, 0, 0)).unwrap();
    s.run(p.acquire(&mut services, &s, 0, 63)).unwrap();
    s.run(p.acquire(&mut services, &s, 0, 63)).unwrap();
    assert_eq!(p.clients(0), Ok(1 | 1 << 63));
    assert_eq!(s.now(), Instant::ZERO + us(1010));
    let operations = services.attempts.iter().map(|x| x.1).collect::<Vec<_>>();
    let enable = |i| Call::Power(R[i], true);
    assert_eq!(
        operations,
        [
            enable(0),
            enable(1),
            enable(2),
            enable(3),
            enable(4),
            Call::Power(R[5], false),
            enable(5),
            enable(6)
        ]
    );
    assert_eq!(services.attempts[5].0, Instant::ZERO + us(7));
    assert_eq!(services.attempts[6].0, Instant::ZERO + us(1007));
    s.run(p.acquire(&mut services, &s, 1, 3)).unwrap();
    assert_eq!(services.attempts.len(), 9);
    assert_eq!(s.now(), Instant::ZERO + us(1010));
    assert_eq!(p.owners(2), Ok(3));
    s.run(p.release(&mut services, &s, 0, 63)).unwrap();
    assert_eq!(services.attempts.len(), 9);
    s.run(p.release(&mut services, &s, 0, 0)).unwrap();
    assert_eq!(services.attempts.len(), 12);
    assert_eq!(p.owners(2), Ok(2));
    assert!(!services.active(R[6]));
    assert!(services.active(R[4]));
    s.run(p.release(&mut services, &s, 1, 3)).unwrap();
    assert_eq!(services.attempts.len(), 17);
    assert_eq!(
        s.run(p.release(&mut services, &s, 1, 3)),
        Err(Invalid::Client(3).into())
    );
    assert_eq!(
        s.run(p.acquire(&mut services, &s, 2, 3)),
        Err(Invalid::Sequence(2).into())
    );
    assert_eq!(
        s.run(p.acquire(&mut services, &s, 0, 64)),
        Err(Invalid::Client(64).into())
    );
    assert!(R.iter().all(|r| !services.active(*r)));
    assert_eq!(bits, [0; 10]);
}

#[test]
fn every_partial_startup_failure_releases_only_acquired_resources() {
    for i in 0..8 {
        for applied in [false, true] {
            let (s, mut services) = setup();
            let mut bits = [0; 10];
            let mut p = Power::new(&R, &PROGRAMS, &mut bits).unwrap();
            services.inject(Injection {
                attempt: i,
                kind: Kind::Device,
                applied,
            });
            let result = s.run(p.acquire(&mut services, &s, 0, 1));
            assert!(matches!(
                result,
                Err(Error::Device(Fault::Resource {
                    kind: Kind::Device,
                    ..
                }))
            ));
            assert_eq!(p.pending(), None);
            assert!(R.iter().all(|r| !services.active(*r)));
            assert_eq!(bits, [0; 10]);
        }
    }
}

#[test]
fn unwind_failure_preserves_exact_location_and_prior_clients() {
    let (s, mut services) = setup();
    let mut bits = [0; 10];
    let mut p = Power::new(&R, &PROGRAMS, &mut bits).unwrap();
    s.run(p.acquire(&mut services, &s, 1, 7)).unwrap();
    let index = services.attempts.len();
    services.inject(Injection {
        attempt: index + 3,
        kind: Kind::Timeout,
        applied: true,
    });
    services.inject(Injection {
        attempt: index + 4,
        kind: Kind::Device,
        applied: false,
    });
    assert_eq!(
        s.run(p.acquire(&mut services, &s, 0, 1)),
        Err(Fault::Rollback {
            initial: Kind::Timeout,
            release: Kind::Device
        }
        .into())
    );
    let t = p.pending().unwrap();
    assert!(t.rollback && !t.active);
    assert_eq!((t.position, t.phase), (0, Phase::Apply));
    assert_eq!(
        s.run(p.release(&mut services, &s, 1, 7)),
        Err(Invalid::Pending.into())
    );
    s.run(p.resume(&mut services, &s)).unwrap();
    assert_eq!(p.clients(0), Ok(0));
    assert_eq!(p.clients(1), Ok(128));
    assert!(!services.active(R[6]));
    for index in [0, 2, 3, 4, 7] {
        assert!(services.active(R[index]));
    }
    s.run(p.release(&mut services, &s, 1, 7)).unwrap();
    assert_eq!(bits, [0; 10]);
}

#[test]
fn lost_reply_and_canceled_delay_can_resume_or_abort() {
    let (s, mut services) = setup();
    let mut bits = [0; 10];
    let mut p = Power::new(&R, &PROGRAMS, &mut bits).unwrap();
    assert!(
        s.run_within(us(100), p.acquire(&mut services, &s, 0, 1))
            .is_none()
    );
    assert_eq!(p.pending().unwrap().phase, Phase::Hold);
    s.run(p.abort(&mut services, &s)).unwrap();
    assert!(!services.active(R[5]));
    assert_eq!(p.pending(), None);
    services.delay = ms(1);
    assert!(
        s.run_within(us(500), p.acquire(&mut services, &s, 1, 3))
            .is_none()
    );
    assert_eq!(p.pending().unwrap().phase, Phase::Apply);
    assert!(services.active(R[0]));
    s.run(p.resume(&mut services, &s)).unwrap();
    assert_eq!(p.clients(1), Ok(8));
    assert!(
        s.run_within(us(500), p.release(&mut services, &s, 1, 3))
            .is_none()
    );
    assert_eq!(p.pending().unwrap().phase, Phase::Apply);
    assert!(!services.active(R[4]));
    s.run(p.resume(&mut services, &s)).unwrap();
    assert_eq!(bits, [0; 10]);
}

#[test]
fn service_removal_halts_calls_and_retains_partial_ownership() {
    let (s, mut services) = setup();
    let mut bits = [0; 10];
    let mut p = Power::new(&R, &PROGRAMS, &mut bits).unwrap();
    services.inject(Injection {
        attempt: 3,
        kind: Kind::Gone,
        applied: false,
    });
    assert_eq!(s.run(p.acquire(&mut services, &s, 0, 1)), Err(Error::Gone));
    assert_eq!(services.attempts.len(), 4);
    assert!(p.pending().unwrap().rollback);
    assert_eq!(p.owners(0), Ok(1));
    p.after_reset();
    assert_eq!(p.pending(), None);
    assert_eq!(bits, [0; 10]);
}

#[test]
fn reject_invalid_resource_pairing_before_changing_storage() {
    let mut bits = [3; 10];
    assert_eq!(
        Power::new(&R, &PROGRAMS, &mut bits[..9]).err(),
        Some(Invalid::Storage.into())
    );
    for (seq, e) in [
        (
            Sequence {
                up: &[Step::new(0)],
                down: &[],
            },
            Invalid::Sequence(0),
        ),
        (
            Sequence {
                up: &[Step::new(0)],
                down: &[Step::new(1)],
            },
            Invalid::Sequence(0),
        ),
        (
            Sequence {
                up: &[Step::new(0); 2],
                down: &[Step::new(0); 2],
            },
            Invalid::Sequence(0),
        ),
        (
            Sequence {
                up: &[Step::new(0).pulse()],
                down: &[Step::new(0)],
            },
            Invalid::Resource(0),
        ),
        (
            Sequence {
                up: &[Step::new(9)],
                down: &[Step::new(9)],
            },
            Invalid::Resource(9),
        ),
    ] {
        assert_eq!(Power::new(&R, &[seq], &mut bits).err(), Some(e.into()));
    }
    assert_eq!(
        Power::new(
            &[R[2], Resource::Regulator { id: 9, uv: None }],
            &[],
            &mut bits
        )
        .err(),
        Some(Invalid::Resource(1).into())
    );
    assert_eq!(bits, [3; 10]);
}

#[test]
fn custom_pulse_is_separate_from_step_settle() {
    use google_lwis::platform::power::Timeouts;
    let (s, mut services) = setup();
    let mut bits = [0; 10];
    let timing = Timeouts { pulse: us(39) };
    let mut power = Power::with_timeouts(&R, &PROGRAMS, &mut bits, timing).unwrap();
    assert_eq!(power.timeouts(), timing);
    s.run(power.acquire(&mut services, &s, 0, 0)).unwrap();
    assert_eq!(services.attempts[5].0, Instant::ZERO + us(7));
    assert_eq!(services.attempts[6].0, Instant::ZERO + us(46));
    assert_eq!(s.now(), Instant::ZERO + us(49));
}
