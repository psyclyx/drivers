//! Adaptive frequency limits, hold times and GS firmware integration.
use gs_ppc::{
    Channel, Config, Controller, Counts, Delay, Governor, Invalid, Limits, Point, Policy, Request,
    Sample, Tuning,
};
use gs_ppc_model::{Model, STRIDE};
use hw::{Instant, Mmio, time::ms};
use sim::{DMA_BASE, Sim};
const START: Instant = Instant::from_nanos(0);
const LEVELS: [Point; 3] = [
    Point {
        memory: 1_000_000,
        internal: 750_000,
    },
    Point {
        memory: 700_000,
        internal: 500_000,
    },
    Point {
        memory: 500_000,
        internal: 375_000,
    },
];
const POLICY: Policy<'static, 2> = Policy {
    target: [20, 40],
    tuning: Tuning {
        sample_ms: 20,
        hold_ms: 60,
        hispeed_load: 100,
        hispeed_khz: 1_300_000,
        tolerance: 1,
    },
    delays: &[],
    bus: Some(1),
    levels: &LEVELS,
};
fn sample(end: u64, period: u64, load: [u32; 2]) -> Sample<2, 2> {
    let raw = load.map(|busy| Counts {
        ccnt: 1000,
        pmcnt0: 0,
        pmcnt1: busy,
    });
    Sample {
        end: START + ms(end),
        elapsed_ns: period * 1_000_000,
        raw,
        groups: core::array::from_fn(|i| Channel {
            index: i,
            count: raw[i],
        }),
    }
}
#[test]
fn history() {
    let mut g = Governor::<2>::new(POLICY, START).unwrap();
    let first = g
        .update(&sample(20, 20, [40, 50]), 800_000, Limits::OPEN)
        .unwrap();
    assert_eq!(first.request.memory, 400_000);
    let peak = g
        .update(&sample(40, 20, [40, 50]), 800_000, Limits::OPEN)
        .unwrap();
    assert_eq!(
        peak.request,
        Request {
            memory: 1_600_000,
            internal: 750_000
        }
    );
    assert_eq!((peak.group, peak.load), (0, 40));
    assert_eq!(peak.poll, START + ms(80));
    assert_eq!(peak.slack, Some(START + ms(100)));
    for time in [70, 100] {
        let next = g
            .update(&sample(time, 30, [10, 10]), 800_000, Limits::OPEN)
            .unwrap();
        assert_eq!(next.request.memory, 1_600_000);
    }
    let low = g
        .update(&sample(130, 30, [10, 10]), 800_000, Limits::OPEN)
        .unwrap();
    assert_eq!(low.request.memory, 400_000);
    let boost = g
        .update(
            &sample(160, 30, [0, 120]),
            500_000,
            Limits {
                minimum: 400_000,
                maximum: 1_200_000,
            },
        )
        .unwrap();
    assert_eq!(boost.group, 1);
    assert_eq!(boost.request.memory, 1_200_000);
    assert_eq!(g.constrained(Limits::OPEN).memory, 1_300_000);
    assert_eq!(
        g.constrained(Limits {
            minimum: 1_500_000,
            maximum: 1_000_000
        })
        .memory,
        1_000_000
    );
    assert_eq!(
        g.update(&sample(160, 30, [0, 0]), 500_000, Limits::OPEN),
        Err(Invalid::Time.into())
    );
    g.reset(START + ms(160));
    assert_eq!(g.constrained(Limits::OPEN), Request::OFF);
}
#[test]
fn rolling() {
    let mut g = Governor::<2, 4>::new(POLICY, START).unwrap();
    for n in 1..=40 {
        let d = g
            .update(
                &sample(n * 25, 25, [if n % 5 == 0 { 80 } else { 2 }, 3]),
                1_000_000,
                Limits::OPEN,
            )
            .unwrap();
        let held = n >= 5 && n % 5 <= 2;
        assert_eq!(
            d.request.memory,
            if held { 2_000_000 } else { 500_000 },
            "n={n}"
        );
    }
    let mut empty = sample(1025, 25, [10, 20]);
    empty.groups[0].count.ccnt = 0;
    empty.groups[1].count.ccnt = 0;
    let last = g.update(&empty, 1_000_000, Limits::OPEN).unwrap();
    assert_eq!(last.request.memory, 2_000_000);
    let quiet = g
        .update(&sample(1050, 25, [0, 0]), 1_000_000, Limits::OPEN)
        .unwrap();
    assert_eq!(quiet.request.memory, 500_000);
}
#[test]
fn delays() {
    let mut g = Governor::<2>::new(
        Policy {
            delays: &[
                Delay { khz: 0, ms: 21 },
                Delay {
                    khz: 600_000,
                    ms: 36,
                },
            ],
            ..POLICY
        },
        START,
    )
    .unwrap();
    let a = g
        .update(&sample(25, 25, [0, 0]), 1_000_000, Limits::OPEN)
        .unwrap();
    assert_eq!(a.request.memory, 1_000_000);
    assert_eq!(a.release, Some(START + ms(30)));
    let b = g
        .update(&sample(30, 5, [0, 0]), 1_000_000, Limits::OPEN)
        .unwrap();
    assert_eq!(b.request.memory, 500_000);
    assert_eq!(b.release, None);
    let limit = Limits {
        minimum: 600_000,
        maximum: 650_000,
    };
    let capped = g.update(&sample(55, 25, [1, 0]), 1_400_000, limit).unwrap();
    assert_eq!(capped.request.memory, 650_000);
    assert_eq!(capped.release, None);
}
#[test]
fn invalid() {
    for p in [
        Policy {
            target: [0, 1],
            ..POLICY
        },
        Policy {
            bus: None,
            ..POLICY
        },
        Policy {
            bus: Some(2),
            ..POLICY
        },
        Policy {
            levels: &[],
            ..POLICY
        },
        Policy {
            delays: &[Delay { khz: 1, ms: 10 }],
            ..POLICY
        },
    ] {
        assert!(Governor::<2>::new(p, START).is_err());
    }
    assert!(Governor::<2, 1>::new(POLICY, START).is_err());
    assert_eq!(POLICY.internal(0), 375_000);
    assert_eq!(POLICY.internal(700_000), 500_000);
    assert_eq!(POLICY.internal(700_001), 750_000);
    assert_eq!(POLICY.internal(u32::MAX), 750_000);
}
#[test]
fn linked() {
    use gs_dvfs::{
        Controller as Domain,
        clocks::{Clocks, Output},
    };
    use gs_dvfs_model::{Plugin, domain};
    let s = Sim::new(Model::<3>::default(), DMA_BASE);
    let mmio = s.mmio();
    let mut c = Controller::new(
        [mmio.window(0), mmio.window(STRIDE), mmio.window(STRIDE * 2)],
        Config {
            groups: [2, 1],
            continuous: false,
        },
    );
    let mut fw = Plugin::default();
    let mut memory = Domain::new(domain(0), true);
    let mut internal = Domain::new(domain(1), false);
    s.run(memory.start(&mut fw, &s)).unwrap();
    s.run(internal.start(&mut fw, &s)).unwrap();
    let mut outputs = [
        Output::new(&mut memory, 0, 1_500_000).unwrap(),
        Output::new(&mut internal, 0, 750_000).unwrap(),
    ];
    let mut clocks = Clocks::new(&mut outputs).unwrap();
    let mut client = clock::Pair::new(0, 1).unwrap();
    let mut g = Governor::<2>::new(POLICY, s.now()).unwrap();
    c.start(&s).unwrap();
    s.advance(ms(25));
    s.with_device(|m, cx| {
        m.traffic(cx, 0, 0, 200);
        m.traffic(cx, 1, 0, 1250);
        m.traffic(cx, 2, 0, 1500);
    });
    let decision = g
        .update(&c.sample(&s).unwrap(), 500_000, Limits::OPEN)
        .unwrap();
    assert_eq!(
        decision.request,
        Request {
            memory: 1_000_000,
            internal: 750_000
        }
    );
    s.run(client.apply(&mut clocks, &mut fw, &s, decision.request))
        .unwrap();
    assert_eq!(&fw.running[..2], &[1_000_000, 750_000]);
    c.stop(&s).unwrap();
    s.run(client.apply(&mut clocks, &mut fw, &s, Request::OFF))
        .unwrap();
    assert_eq!(&fw.running[..2], &[500_000, 375_000]);
}
