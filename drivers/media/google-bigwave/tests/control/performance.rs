//! Real clock providers, a directional BTS path and redelivery.
use super::*;
use crate::policy::{BASE, ENCODE, policy};
use clock::Demand as Rate;
use exynos_bts::{
    Governor,
    vote::{Client, Fabric, Topology},
};
use google_bigwave::{Demand, Performance, Resources, Vote, Votes};
use gs_dvfs::{
    Controller as Domain,
    clocks::{Clocks, Output},
};
use gs_dvfs_model::{Plugin, domain};
use hw::Kind;
use interconnect::Traffic;

#[test]
fn both_directions_reserve_bandwidth_and_change_real_rates_before_dispatch() {
    let s = world();
    let fields = fields();
    let mut image = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut image);
    let mut codec_fw = Plugin::default();
    let mut memory_fw = Plugin::default();
    let mut codec = Domain::new(domain(0), false);
    let mut mif = Domain::new(domain(0), false);
    let mut int = Domain::new(domain(1), false);
    s.run(codec.start(&mut codec_fw, &s)).unwrap();
    s.run(mif.start(&mut memory_fw, &s)).unwrap();
    s.run(int.start(&mut memory_fw, &s)).unwrap();
    let mut codec_out = [Output::new(&mut codec, 0, u32::MAX).unwrap()];
    let mut memory_out = [
        Output::new(&mut mif, 0, u32::MAX).unwrap(),
        Output::new(&mut int, 0, u32::MAX).unwrap(),
    ];
    let mut clocks = Clocks::new(&mut codec_out).unwrap();
    let mut memory = Clocks::new(&mut memory_out).unwrap();
    let mut governor = Governor::new(
        Topology {
            mif: 0,
            internal: 1,
            levels: &[],
            noc: true,
        },
        [Client {
            fabric: Fabric::Nocl2ab,
            width: 16,
            realtime: false,
        }],
    )
    .unwrap();
    let mut opp = crate::policy::OPP;
    opp[2].khz = 750_000;
    opp[3].khz = 1_000_000;
    let table =
        google_bigwave::Policy::new(c.config().revision, &opp, &crate::policy::BANDWIDTH, 0)
            .unwrap();
    let mut votes = Votes::default();
    for (direction, bw) in [(Direction::Decode, BASE), (Direction::Encode, ENCODE)] {
        let token = push(&mut c, p, direction).unwrap();
        let mut provider = Performance {
            clocks: &mut clocks,
            clock_bus: &mut codec_fw,
            fabric: &mut governor.port(&mut memory, 0),
            fabric_bus: &mut memory_fw,
            core: 0,
            memory: None,
        };
        let dispatch = s
            .run(c.reserve(&s, table, &mut votes, &mut provider))
            .unwrap()
            .unwrap();
        assert_eq!(dispatch.token(), token);
        assert_eq!(governor.bandwidth(0), Some(bw.traffic()));
        assert_eq!(votes.active().khz, 750_000);
        assert_eq!(codec_fw.running[0], 1_000_000);
        assert_eq!(votes.active().bandwidth, bw);
        s.with_device(|m, _| m.enqueue(script()));
        let done = s.run(c.execute(&s, dispatch)).unwrap();
        assert!(done.successful());
        c.release(token).unwrap();
    }
    let mut provider = Performance {
        clocks: &mut clocks,
        clock_bus: &mut codec_fw,
        fabric: &mut governor.port(&mut memory, 0),
        fabric_bus: &mut memory_fw,
        core: 0,
        memory: None,
    };
    assert_eq!(
        s.run(c.reserve(&s, table, &mut votes, &mut provider)),
        Ok(None)
    );
    assert_eq!(votes.active().bandwidth, ENCODE);
    s.advance(ms(5));
    assert!(c.expire(s.now()).unwrap());
    s.run(votes.apply(&mut provider, &s, table.vote(Demand::default())))
        .unwrap();
    assert_eq!(governor.bandwidth(0), Some(Traffic::OFF));
    assert_eq!(codec_fw.running[0], 500_000);
    assert_eq!(votes.active(), Vote::default());
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn interrupted_clock_keeps_queued_work_and_requires_recovery() {
    let s = world();
    let fields = fields();
    let mut image = [0; WORDS];
    let (mut c, p) = setup(&s, &fields, &mut image);
    let mut clocks = clock_model::Model {
        delay: us(100),
        ..clock_model::Model::default()
    };
    let mut fabric = interconnect_model::Directional::default();
    let mut provider = Performance {
        clocks: &mut clocks,
        clock_bus: &mut (),
        fabric: &mut fabric,
        fabric_bus: &mut (),
        core: 0_u8,
        memory: None,
    };
    let mut votes = Votes::default();
    let table = policy(Revision::Wave);
    let token = push(&mut c, p, Direction::Decode).unwrap();
    assert_eq!(
        s.run(c.reserve(&s, policy(Revision::Ocean), &mut votes, &mut provider)),
        Err(Invalid::Table.into())
    );
    assert!(
        s.run_within(us(10), c.reserve(&s, table, &mut votes, &mut provider))
            .is_none()
    );
    let next = c.next_job().unwrap().unwrap();
    assert_eq!(next.token(), token);
    assert_eq!(votes.pending(), Some(table.vote(next.demand())));
    assert_eq!(
        s.run(c.reserve(&s, table, &mut votes, &mut provider)),
        Err(Invalid::Vote.into())
    );
    assert_eq!(provider.fabric.accepted, [Traffic::kbps(100, 200, 450, 0)]);
    assert_eq!(provider.clocks.attempts, [(0, Rate::Rate(220_000_000))]);
    provider.fabric.reject = Some(Kind::Device);
    assert_eq!(
        s.run(votes.restore(&mut provider, &s)),
        Err(DeviceFault::Power(Kind::Device).into())
    );
    s.run(votes.restore(&mut provider, &s)).unwrap();
    assert_eq!(provider.fabric.accepted.last(), Some(&Traffic::OFF));
    assert_eq!(
        s.run(c.reserve(&s, table, &mut votes, &mut provider)),
        Ok(Some(next))
    );
    c.cancel(token).unwrap();
    s.run(c.stop(&s)).unwrap();
    s.run(votes.apply(&mut provider, &s, Vote::default()))
        .unwrap();
}

#[test]
fn distinct_optional_memory_floor_and_rejection_before_any_change() {
    let s = world();
    let mut clocks = clock_model::Model::default();
    let mut fabric = interconnect_model::Directional::default();
    let mut provider = Performance {
        clocks: &mut clocks,
        clock_bus: &mut (),
        fabric: &mut fabric,
        fabric_bus: &mut (),
        core: 0_u8,
        memory: None,
    };
    let vote = Vote {
        khz: 300_000,
        memory_khz: 500_000,
        bandwidth: BASE,
    };
    assert_eq!(s.run(provider.set(&s, vote)), Err(Kind::Invalid));
    provider.memory = Some(0);
    assert_eq!(s.run(provider.set(&s, vote)), Err(Kind::Invalid));
    assert_eq!(provider.fabric.accepted.len(), 0);
    provider.memory = Some(2);
    s.run(provider.set(&s, vote)).unwrap();
    s.run(provider.set(&s, Vote::default())).unwrap();
    assert_eq!(provider.fabric.accepted, [BASE.traffic(), Traffic::OFF]);
    assert_eq!(
        provider.clocks.attempts,
        [
            (2, Rate::Rate(500_000_000)),
            (0, Rate::Rate(300_000_000)),
            (2, Rate::Off),
            (0, Rate::Off)
        ]
    );
}
