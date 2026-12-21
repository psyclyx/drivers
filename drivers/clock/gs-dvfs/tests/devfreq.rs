//! Consumer-first decreases and supplier-first raises on ACPM.
use clock::{Ceiling, Demand, Provider};
use gs_dvfs::{
    Error, Fault, Invalid,
    constraints::{Graph, Link, Row, Setting},
    devfreq::{Boost, Config, Manager, State},
    opp::{Limits, Table},
};
use gs_dvfs_model::{Injection, Plugin, domain};
use hw::{NopHal, hal::block_on, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
const CLOCKS: [Config; 2] = [
    Config {
        fvp: Some(5),
        publish_max: true,
        reboot: 1_000_000,
        ..Config::OPEN
    },
    Config {
        fvp: Some(11),
        publish_max: true,
        ..Config::OPEN
    },
];
const LINKS: [Link<'static>; 1] = [Link {
    source: 0,
    supply: 1,
    rows: &[
        Row {
            khz: 1_500_000,
            constraint_khz: 750_000,
        },
        Row {
            khz: 1_000_000,
            constraint_khz: 375_000,
        },
    ],
}];
const HIGH: Demand = Demand::from_khz(1_300_000);
const LIMIT: Ceiling = Ceiling::Rate(400_000_000);
fn tables() -> [Table<'static>; 2] {
    [0, 1].map(|n| Table::new(domain(n), Limits::OPEN).unwrap())
}
fn running() -> (Manager<'static, 2>, Plugin) {
    let mut m = Manager::new(tables(), CLOCKS, &LINKS).unwrap();
    let mut p = Plugin::default();
    run(m.start(&mut p, &NopHal)).unwrap();
    assert_eq!(p.running, [500_000, 375_000]);
    assert_eq!(p.initial, [1_000_000, 375_000]);
    assert_eq!(p.policy, [1_500_000, 750_000]);
    p.log.clear();
    (m, p)
}
#[test]
fn order() {
    let (mut m, mut p) = running();
    run(m.request(&mut p, &NopHal, 0, HIGH)).unwrap();
    assert_eq!(p.log, [[1, 750_000, 0, 0], [0, 1_500_000, 0, 0]]);
    assert_eq!(p.running, [1_500_000, 750_000]);
    p.log.clear();
    run(m.request(&mut p, &NopHal, 1, LIMIT)).unwrap();
    assert_eq!(p.running, [1_000_000, 375_000]);
    assert_eq!(
        p.log,
        [
            [0, 1_000_000, 0, 0],
            [0, 1_000_000, 4, 0],
            [1, 375_000, 0, 0],
            [1, 375_000, 4, 0]
        ]
    );
    p.log.clear();
    run(m.request(&mut p, &NopHal, 1, Ceiling::Unbounded)).unwrap();
    assert_eq!(
        p.log,
        [
            [1, 750_000, 4, 0],
            [1, 750_000, 0, 0],
            [0, 1_500_000, 4, 0],
            [0, 1_500_000, 0, 0]
        ]
    );
    assert_eq!(m.setting(0).unwrap().rate, 1_500_000);
    p.inject(Injection::Limits([1_000_000, 750_000]));
    assert_eq!(run(m.rate(&mut p, &NopHal, 0)), Ok(1_000_000));
    assert_eq!(m.setting(0).unwrap().rate, 1_500_000);
}
#[test]
fn recovery() {
    for n in 0..4 {
        let (mut m, mut p) = running();
        run(m.request(&mut p, &NopHal, 0, HIGH)).unwrap();
        p.inject(Injection::RejectAt(p.log.len() + n, 8));
        assert_eq!(
            run(m.request(&mut p, &NopHal, 1, LIMIT)),
            Err(Fault::Status(8).into())
        );
        assert_eq!(m.pending(), Some(u8::from(n >= 2)));
        assert_eq!(m.setting(0), Err(Invalid::State.into()));
        assert!(run(m.suspend(&mut p, &NopHal)).is_err());
        p.gone = true;
        assert_eq!(run(m.refresh(&mut p, &NopHal)), Err(Error::Gone));
        p.gone = false;
        run(m.refresh(&mut p, &NopHal)).unwrap();
        assert_eq!(p.running, [1_500_000, 750_000]);
        assert_eq!(p.policy, [1_500_000, 750_000]);
        assert_eq!(m.pending(), None);
    }
    let (mut m, mut p) = running();
    let mut votes = clock::Manager::<u8, 1>::new();
    p.inject(Injection::RejectAt(1, 4));
    assert!(run(votes.port(&mut m, 4).request(&mut p, &NopHal, 0, HIGH)).is_err());
    assert_eq!(p.running, [500_000, 750_000]);
    run(votes.recover(&mut m, &mut p, &NopHal)).unwrap();
    assert_eq!(p.running, [500_000, 375_000]);
    assert_eq!(votes.pending(), None);
}
#[test]
fn transition() {
    for index in 0..6 {
        let (mut m, mut p) = running();
        run(m.request(&mut p, &NopHal, 0, HIGH)).unwrap();
        p.inject(Injection::RejectAt(p.log.len() + index, 9));
        assert_eq!(
            run(m.suspend(&mut p, &NopHal)),
            Err(Fault::Status(9).into())
        );
        assert_eq!(m.state(), State::Suspending);
        assert!(run(m.resume(&mut p, &NopHal)).is_err());
        run(m.suspend(&mut p, &NopHal)).unwrap();
        assert_eq!(p.running, [500_000, 375_000]);
        assert!(!p.active[&5] && !p.active[&11]);
        assert_eq!(m.state(), State::Suspended);
        assert!(run(m.request(&mut p, &NopHal, 1, Demand::Off)).is_err());
        p.inject(Injection::RejectAt(p.log.len() + index, 6));
        assert_eq!(run(m.resume(&mut p, &NopHal)), Err(Fault::Status(6).into()));
        assert_eq!(m.state(), State::Resuming);
        run(m.resume(&mut p, &NopHal)).unwrap();
        assert_eq!(p.running, [1_500_000, 750_000]);
        assert!(p.active[&5] && p.active[&11]);
        run(m.request(&mut p, &NopHal, 0, Demand::Off)).unwrap();
        run(m.reboot(&mut p, &NopHal)).unwrap();
        assert_eq!(m.state(), State::Reboot);
        assert_eq!(p.running, [1_000_000, 375_000]);
        m.stop(&NopHal).unwrap();
    }
}
#[test]
fn boost() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut cfg = CLOCKS;
    let until = s.now() + ms(500);
    cfg[0].boost = Some(Boost {
        khz: 1_500_000,
        until,
    });
    let mut m = Manager::new(tables(), cfg, &LINKS).unwrap();
    let mut p = Plugin::default();
    p.inject(Injection::RejectAt(1, 4));
    assert!(s.run(m.start(&mut p, &s)).is_err());
    assert_eq!(m.state(), State::Starting);
    s.run(m.start(&mut p, &s)).unwrap();
    assert_eq!(m.deadline(s.now()), Some(until));
    assert_eq!(p.running, [1_500_000, 750_000]);
    s.advance(ms(500));
    assert_eq!(m.deadline(s.now()), None);
    s.run(m.refresh(&mut p, &s)).unwrap();
    assert_eq!(p.running, [500_000, 375_000]);
}
#[test]
fn invalid() {
    let first = LINKS[0];
    for link in [
        Link {
            source: 1,
            supply: 0,
            ..first
        },
        Link { supply: 2, ..first },
        Link { rows: &[], ..first },
        Link { source: 1, ..first },
        Link {
            rows: &[Row {
                khz: 1,
                constraint_khz: 0,
            }],
            ..first
        },
    ] {
        assert!(Graph::<2>::new(&[first, link]).is_err());
    }
    let links = [Link {
        rows: &[Row {
            khz: 500_000,
            constraint_khz: 750_000,
        }],
        ..first
    }];
    let g = Graph::<2>::new(&links).unwrap();
    assert_eq!(
        g.resolve(
            &tables(),
            [
                Setting::OPEN,
                Setting {
                    rate: 0,
                    maximum: 375_000
                }
            ]
        ),
        Err(Invalid::Frequency.into())
    );
    assert!(Manager::new(tables(), [CLOCKS[0]; 2], &LINKS).is_err());
    assert!(Manager::new([tables()[0]; 2], CLOCKS, &LINKS).is_err());
}
#[test]
fn send() {
    gs_acpm_model::with_queue::<4>(|mut p| {
        let mut m = Manager::new(tables(), CLOCKS, &LINKS).unwrap();
        {
            let f = m.start(&mut p, &NopHal);
            hw::testing::assert_send(&f);
            println!("devfreq_start {}", size_of_val(&f));
        }
        {
            let f = m.request(&mut p, &NopHal, 0, HIGH);
            hw::testing::assert_send(&f);
            println!("devfreq_vote {}", size_of_val(&f));
        }
        {
            let f = m.resume(&mut p, &NopHal);
            hw::testing::assert_send(&f);
            println!("devfreq_resume {}", size_of_val(&f));
        }
    });
}
proptest! {
    #[test]
    fn arbitration(src in 0..=2_000_000u32,supply in 0..=1_000_000u32,top in 500_000..=1_600_000u32,cap in 375_000..=800_000u32){
        let g=Graph::<2>::new(&LINKS).unwrap();
        let out=g.resolve(&tables(),[Setting{rate:src,maximum:top},Setting{rate:supply,maximum:cap}]).unwrap();
        let need=|x|if x>1_000_000{750_000}else{375_000};
        let mut candidates=vec![500_000,1_000_000,1_500_000];
        candidates.retain(|&x|x<=top&&need(x)<=cap);
        let highest=*candidates.last().unwrap();
        let expected=candidates.into_iter().find(|&x|x>=src).unwrap_or(highest);
        prop_assert_eq!(out[0].maximum,highest);
        prop_assert_eq!(out[0].rate,expected);
        let bus=if supply.max(need(expected))>375_000 && cap>=750_000{750_000}else{375_000};
        prop_assert_eq!(out[1].rate,bus);
        prop_assert!(out[1].rate>=need(out[0].rate));
    }
}

#[test]
fn local_ceiling_updates_the_plan_without_traffic() {
    let mut m = Manager::new(tables(), [Config::OPEN; 2], &LINKS).unwrap();
    let mut p = Plugin::default();
    run(m.start(&mut p, &NopHal)).unwrap();
    p.log.clear();
    let running = p.running;
    let firmware = p.policy;
    run(m.request(&mut p, &NopHal, 1, LIMIT)).unwrap();
    assert_eq!(
        m.setting(0).unwrap(),
        Setting {
            rate: 500_000,
            maximum: 1_000_000
        }
    );
    assert_eq!(
        m.setting(1).unwrap(),
        Setting {
            rate: 375_000,
            maximum: 375_000
        }
    );
    run(m.request(&mut p, &NopHal, 1, Ceiling::Unbounded)).unwrap();
    assert_eq!(m.setting(0).unwrap().maximum, 1_500_000);
    assert_eq!(m.setting(1).unwrap().maximum, 750_000);
    assert_eq!(p.policy, firmware);
    assert_eq!(p.running, running);
    assert_eq!(p.log, Vec::<[u32; 4]>::new());
}

#[test]
fn cancellation_across_linked_clocks() {
    use core::{pin::pin, task::Poll};
    use hw::exec::step;
    use ipc_model::Interrupted;
    use sim::Interruption;

    #[derive(Clone, Copy, Debug)]
    enum Phase {
        Start,
        Raise,
        Limit,
        Release,
        Sleep,
        Wake,
        Reboot,
    }
    use Phase::{Limit, Raise, Reboot, Release, Sleep, Start, Wake};

    fn prepare(phase: Phase) -> (Manager<'static, 2>, Plugin) {
        if matches!(phase, Start) {
            return (
                Manager::new(tables(), CLOCKS, &LINKS).unwrap(),
                Plugin::default(),
            );
        }
        let (mut manager, mut fw) = running();
        if matches!(phase, Limit | Release | Sleep | Wake) {
            run(manager.request(&mut fw, &NopHal, 0, HIGH)).unwrap();
        }
        if matches!(phase, Release) {
            run(manager.request(&mut fw, &NopHal, 1, LIMIT)).unwrap();
        }
        if matches!(phase, Wake) {
            run(manager.suspend(&mut fw, &NopHal)).unwrap();
        }
        fw.log.clear();
        (manager, fw)
    }

    async fn apply(
        phase: Phase,
        m: &mut Manager<'_, 2>,
        p: &mut impl ipc::Rpc<4>,
    ) -> Result<(), Error> {
        match phase {
            Start => m.start(p, &NopHal).await,
            Raise => m.request(p, &NopHal, 0, HIGH).await,
            Limit => m.request(p, &NopHal, 1, LIMIT).await,
            Release => m.request(p, &NopHal, 1, Ceiling::Unbounded).await,
            Sleep => m.suspend(p, &NopHal).await,
            Wake => m.resume(p, &NopHal).await,
            Reboot => m.reboot(p, &NopHal).await,
        }
    }

    let mut total = 0;
    for phase in [Start, Raise, Limit, Release, Sleep, Wake, Reboot] {
        let (mut expected, mut baseline) = prepare(phase);
        run(apply(phase, &mut expected, &mut baseline)).unwrap();
        let boundaries = baseline.log.len() * 2;
        assert!(boundaries > 0);
        for at in 1..=boundaries {
            let (mut m, mut p) = prepare(phase);
            let mut running = p.running;
            let mut cut = Interruption::new(at);
            {
                let mut port = Interrupted {
                    plugin: &mut p,
                    interruption: &mut cut,
                };
                let mut f = pin!(apply(phase, &mut m, &mut port));
                for _ in 0..2 {
                    assert_eq!(step(f.as_mut()), Poll::Pending);
                }
            }
            assert!(cut.hit());
            assert_eq!(p.log.len(), at / 2);
            assert_eq!(m.setting(0), Err(Invalid::State.into()));
            assert_eq!(m.stop(&NopHal), Err(Invalid::State.into()));
            // Roll back the runtime votes before retrying. Resume
            // lifecycle transitions in their interrupted state.
            if matches!(phase, Raise | Limit | Release) {
                run(m.refresh(&mut p, &NopHal)).unwrap();
                assert_eq!(p.running, running);
                assert_eq!(m.pending(), None);
            }
            run(apply(phase, &mut m, &mut p)).unwrap();
            assert_eq!(m.state(), expected.state());
            assert_eq!(m.pending(), None);
            for id in [0, 1] {
                assert_eq!(m.setting(id), expected.setting(id));
            }
            assert_eq!(p.running, baseline.running);
            assert_eq!(p.policy, baseline.policy);
            assert_eq!(p.initial, baseline.initial);
            assert_eq!(p.active, baseline.active);
            for [id, value, op, _] in p.log {
                if op == 0 {
                    running[id as usize] = value;
                    assert!(
                        running[0] <= 1_000_000 || running[1] >= 750_000,
                        "{phase:?} {at} {running:?}"
                    );
                }
            }
            total += 1;
        }
    }
    println!("{total} RPC cancellation boundaries");
}
