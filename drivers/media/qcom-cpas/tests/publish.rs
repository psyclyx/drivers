//! Simultaneous traffic changes, partial publication and explicit replay.
use clock::Demand;
use clock_model::Model;
use hw::{Kind, time::us};
use interconnect::Bandwidth as Bw;
use interconnect_model::Recorder;
use qcom_cpas::{
    Bandwidth, Clock, Error, Fault, Invalid, Merge, Node, Path, Policy,
    publish::{Allocation, Bindings, Dynamic, Level, Manager, Ports, Route, Step},
};
use sim::{DMA_BASE, FlatRegs, Sim};

const NODES: [Node; 3] = [
    Node::Leaf {
        client: 0,
        parent: 2,
        factor: 1,
    },
    Node::Leaf {
        client: 1,
        parent: 2,
        factor: 1,
    },
    Node::Port {
        merge: Merge::Sum,
        factor: 0,
        peak: true,
    },
];
const EXACT: Policy = Policy {
    clock: None,
    camera: 0,
    average: 0,
    peak: 0,
    fallback: 0,
};
const DIRECT: Policy = Policy {
    clock: Some(Clock {
        width: 4,
        minimum: 300,
        margin: 0,
    }),
    ..EXACT
};
const LEVELS: &[Level] = &[
    Level {
        id: 1,
        ahb_hz: 100,
        bandwidth: Bw {
            average: 0,
            peak: 13,
        },
    },
    Level {
        id: 4,
        ahb_hz: 400,
        bandwidth: Bw {
            average: 0,
            peak: 19,
        },
    },
];
const BINDINGS: Bindings<'static, u8, 2> = Bindings {
    ahb: 3,
    camera: Some(4),
    levels: LEVELS,
    routes: [Route::Memory(2), Route::Ahb],
};
const fn path(node: u8, amount: u64, peak: u64) -> Path {
    Path {
        node,
        rate: Bandwidth {
            average: amount,
            peak,
            camera: amount,
        },
    }
}
type Vote = Manager<'static, u8, 3, 2>;
fn manager() -> Vote {
    Manager::new(NODES, DIRECT, BINDINGS).unwrap()
}
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}

#[test]
fn operating_point_ceiling_and_platform_corner_mapping() {
    let d = Dynamic::new(&[(17, 6), (55, 8), (61, 99)], &[(6, 1), (8, 4)]).unwrap();
    for (hz, level) in [
        (0, 1),
        (17, 1),
        (18, 4),
        (55, 4),
        (56, 3),
        (61, 3),
        (62, 7),
        (u64::MAX, 7),
    ] {
        assert_eq!(d.level(hz), level);
    }
    assert_eq!(Dynamic::new(&[], &[]).unwrap().level(1), 7);
    assert!(Dynamic::new(&[(0, 3)], &[]).is_err());
    assert!(Dynamic::new(&[(3, 4), (2, 7)], &[]).is_err());
    assert!(Dynamic::new(&[], &[(8, 3), (8, 4)]).is_err());
}

#[test]
fn reject_ambiguous_and_missing_slots_and_unknown_levels() {
    for mut bindings in [
        Bindings {
            camera: None,
            ..BINDINGS
        },
        Bindings {
            camera: Some(3),
            ..BINDINGS
        },
        Bindings {
            routes: [Route::Ahb; 2],
            ..BINDINGS
        },
        Bindings {
            routes: [Route::Memory(2); 2],
            ..BINDINGS
        },
        Bindings {
            routes: [Route::Ahb, Route::Camera(2)],
            ..BINDINGS
        },
        Bindings {
            routes: [Route::Ahb, Route::Memory(0)],
            ..BINDINGS
        },
        Bindings {
            routes: [Route::Ahb, Route::Memory(255)],
            ..BINDINGS
        },
    ] {
        assert!(matches!(
            Manager::new(NODES, DIRECT, bindings),
            Err(Error::Invalid(Invalid::Port))
        ));
        bindings.camera = None;
        assert!(matches!(
            Manager::new(NODES, EXACT, bindings),
            Err(Error::Invalid(Invalid::Port))
        ));
    }
    let duplicate = [LEVELS[0]; 2];
    let bindings = Bindings {
        levels: &duplicate,
        ..BINDINGS
    };
    assert!(matches!(
        Manager::new(NODES, DIRECT, bindings),
        Err(Error::Invalid(Invalid::Level(1)))
    ));
    let mut m = manager();
    assert_eq!(m.prepare(0, Some(0), &[]), Err(Invalid::Level(0).into()));
    assert_eq!(
        m.prepare(0, Some(4), &[path(1, 100, 0)]),
        Err(Invalid::Path(1).into())
    );
    assert_eq!(m.rollback(), Err(Invalid::State.into()));
    assert_eq!(m.pending(), None);
}

#[test]
fn external_camera_vote_is_peak_only() {
    let s = world();
    let bindings = Bindings {
        ahb: 3,
        camera: None,
        levels: LEVELS,
        routes: [Route::Camera(2), Route::Ahb, Route::Memory(2)],
    };
    let mut m = Manager::new(NODES, EXACT, bindings).unwrap();
    let mut p = Ports {
        clocks: &mut Model::default(),
        power: &mut (),
        fabric: &mut Recorder::default(),
        bus: &mut (),
    };
    m.prepare(1, Some(4), &[path(1, 600, 900)]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(m.plan().clients(), 2);
    assert_eq!(
        m.prepare(0, Some(2), &[path(0, 1, 3)]),
        Err(Invalid::Level(2).into())
    );
    m.prepare(0, Some(1), &[path(0, 150, 250)]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(m.plan().clients(), 3);
    assert_eq!(m.current().camera_hz, 0);
    assert_eq!(
        m.current().paths,
        [
            Bw {
                average: 0,
                peak: 750
            },
            LEVELS[1].bandwidth,
            Bw {
                average: 750,
                peak: 1150
            }
        ]
    );
    m.prepare(1, None, &[]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    m.prepare(0, None, &[]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(m.current(), &Allocation::OFF);
    assert_eq!(
        p.clocks.attempts,
        [
            (3, Demand::Rate(400)),
            (3, Demand::Rate(100)),
            (3, Demand::Off)
        ]
    );
    assert_eq!(p.fabric.accepted.last(), Some(&[Bw::ZERO; 3]));
}

#[test]
fn mixed_vote_reserves_the_larger_rate_in_each_direction_until_settled() {
    let s = world();
    let mut m = manager();
    let mut p = Ports {
        clocks: &mut Model::default(),
        power: &mut (),
        fabric: &mut Recorder::default(),
        bus: &mut (),
    };
    m.prepare(0, Some(1), &[path(0, 700, 1500)]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    m.prepare(0, Some(4), &[path(0, 1100, 1250)]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(
        p.fabric.accepted,
        [
            [
                Bw {
                    average: 700,
                    peak: 1500
                },
                LEVELS[0].bandwidth
            ],
            [
                Bw {
                    average: 1100,
                    peak: 1500
                },
                LEVELS[1].bandwidth
            ],
            [
                Bw {
                    average: 1100,
                    peak: 1250
                },
                LEVELS[1].bandwidth
            ],
        ]
    );
    assert_eq!(
        p.clocks.attempts,
        [
            (3, Demand::Rate(100)),
            (4, Demand::Rate(175)),
            (3, Demand::Rate(400)),
            (4, Demand::Rate(275)),
        ]
    );
    m.prepare(0, None, &[]).unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(
        &p.clocks.attempts[4..],
        &[(4, Demand::Off), (3, Demand::Off)]
    );
    assert_eq!(m.current(), &Allocation::OFF);
}

#[test]
fn retry_uses_the_failed_step_and_aborting_reinstates_previous_client_set() {
    let s = world();
    let mut m = manager();
    let mut p = Ports {
        clocks: &mut Model::default(),
        power: &mut (),
        fabric: &mut Recorder::default(),
        bus: &mut (),
    };
    m.prepare(0, Some(1), &[path(0, 600, 1200)]).unwrap();
    p.fabric.reject = Some(Kind::Gone);
    assert_eq!(s.run(m.publish(&s, &mut p)), Err(Error::Gone));
    assert_eq!(m.pending().unwrap().1, Step::Reserve);
    assert_eq!(p.clocks.attempts.len(), 0);
    p.clocks.fail = Some((1, Kind::Timeout));
    assert_eq!(
        s.run(m.publish(&s, &mut p)),
        Err(Fault::Clock(Kind::Timeout).into())
    );
    assert_eq!(m.pending().unwrap().1, Step::Camera);
    assert_eq!(m.plan().clients(), 0);
    assert_eq!(m.prepare(1, Some(4), &[]), Err(Invalid::Pending.into()));
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(m.plan().clients(), 1);
    assert_eq!(p.fabric.accepted.len(), 1);
    assert_eq!(
        p.clocks.attempts,
        [
            (3, Demand::Rate(100)),
            (4, Demand::Rate(150)),
            (4, Demand::Rate(150))
        ]
    );
    let before = *m.current();
    m.prepare(1, Some(4), &[path(1, 800, 900)]).unwrap();
    p.clocks.fail = Some((4, Kind::Device));
    assert_eq!(
        s.run(m.publish(&s, &mut p)),
        Err(Fault::Clock(Kind::Device).into())
    );
    m.rollback().unwrap();
    assert!(m.rolling_back());
    assert_eq!(m.pending(), Some((&before, Step::Reserve)));
    p.fabric.reject = Some(Kind::Device);
    assert_eq!(
        s.run(m.publish(&s, &mut p)),
        Err(Fault::Fabric(Kind::Device).into())
    );
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(
        &p.clocks.attempts[5..],
        &[(4, Demand::Rate(150)), (3, Demand::Rate(100))]
    );
    assert_eq!(p.fabric.accepted.last(), Some(&before.paths));
    assert_eq!(*m.current(), before);
    assert_eq!(m.plan().clients(), 1);
    assert!(!m.rolling_back());
    assert_eq!(m.pending(), None);
}

#[test]
fn cancellation_at_every_clock_and_path_boundary() {
    for (removing, limit, step) in [
        (false, 1, Step::Reserve),
        (false, 11, Step::Raise),
        (false, 21, Step::Camera),
        (true, 1, Step::Camera),
        (true, 11, Step::Lower),
        (true, 21, Step::Reduce),
    ] {
        let s = world();
        let mut m = manager();
        let mut p = Ports {
            clocks: &mut Model::default(),
            power: &mut (),
            fabric: &mut Recorder::default(),
            bus: &mut (),
        };
        m.prepare(0, Some(1), &[path(0, 600, 1000)]).unwrap();
        if removing {
            s.run(m.publish(&s, &mut p)).unwrap();
            m.prepare(0, None, &[]).unwrap();
        }
        p.clocks.delay = us(10);
        p.fabric.delay = us(10);
        assert!(s.run_within(us(limit), m.publish(&s, &mut p)).is_none());
        assert_eq!(m.pending().unwrap().1, step);
        assert_eq!(m.plan().clients(), u64::from(removing));
        s.run(m.publish(&s, &mut p)).unwrap();
        assert_eq!(m.pending(), None);
        assert_eq!(m.plan().clients(), u64::from(!removing));
    }
}

#[test]
fn publisher_is_send_and_bounded() {
    use hw::{NopHal, testing::assert_send};
    let mut m = manager();
    let mut p = Ports {
        clocks: &mut Model::default(),
        power: &mut (),
        fabric: &mut Recorder::default(),
        bus: &mut (),
    };
    let h = NopHal::new();
    let future = m.publish(&h, &mut p);
    assert_send(&future);
    let n = core::mem::size_of_val(&future);
    eprintln!("CPAS publish future {n} B");
    assert!(n < 2048);
}

#[test]
fn rollback_of_rejected_first_reservation_does_not_repeat_an_invalid_request() {
    let s = world();
    let mut m = manager();
    let mut p = Ports {
        clocks: &mut Model::default(),
        power: &mut (),
        fabric: &mut Recorder::default(),
        bus: &mut (),
    };
    m.prepare(0, Some(1), &[path(0, u64::MAX, u64::MAX)])
        .unwrap();
    p.fabric.reject = Some(Kind::Invalid);
    assert_eq!(
        s.run(m.publish(&s, &mut p)),
        Err(Fault::Fabric(Kind::Invalid).into())
    );
    m.rollback().unwrap();
    s.run(m.publish(&s, &mut p)).unwrap();
    assert_eq!(p.fabric.accepted, [[Bw::ZERO; 2]]);
    assert_eq!(p.clocks.attempts.len(), 0);
    assert_eq!(m.plan().clients(), 0);
}

proptest::proptest! {
    #[test]
    fn normalized_tree_and_published_outputs_agree(
        camera in 1..=u64::MAX, peak in proptest::prelude::any::<u64>(), active in proptest::prelude::any::<bool>()
    ){
        let mut m=manager();
        let s=world();
        let mut p=Ports{clocks:&mut Model::default(),power:&mut (),fabric:&mut Recorder::default(),bus:&mut ()};
        let level=LEVELS[usize::from(active)];
        m.prepare(0, Some(level.id), &[Path{node:0,rate:Bandwidth{camera,average:0,peak}}]).unwrap();
        let proposed=*m.pending().unwrap().0;
        s.run(m.publish(&s,&mut p)).unwrap();
        let traffic=Bw{average:camera,peak};
        proptest::prop_assert_eq!(m.current(),&proposed);
        proptest::prop_assert_eq!(m.current().paths,[traffic,level.bandwidth]);
        proptest::prop_assert_eq!(m.current().camera_hz,camera.max(300).div_ceil(4));
        proptest::prop_assert_eq!(m.plan().clock(),Some(m.current().camera_hz));
        proptest::prop_assert_eq!(p.fabric.accepted.last(),Some(&m.current().paths));
    }
}
