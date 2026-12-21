//! Cross-domain aggregation, counter contention, watchpoint pairing and PM.
mod common;
use arm_cmn::{
    Controller, Direction, Error, Event, Fault, Invalid, Kind, Selector, State, Unsupported,
    Watchpoint, regs,
};
use arm_cmn_model::{Crosspoint, DevicePort, Injection, ModelConfig, TABLE};
use common::{bring_up, selector, world, world_with};
use hw::time::us;
use proptest::prelude::*;
const MISS: Event = Event::all(Kind::Hnf, 1);
const CYCLES: Event = Event::Cycles(None);
fn node(kind: Kind, event: u8, id: u16) -> Event {
    Event::Node {
        selector: selector(kind, event),
        node: Some(id),
    }
}
fn filtered(id: u8) -> Event {
    Event::Node {
        selector: Selector {
            kind: Kind::Hnf,
            event: 15,
            occupancy: id,
        },
        node: None,
    }
}
fn watch(port: u8, second: bool, combine: u8) -> Event {
    Event::Watch {
        node: None,
        watch: Watchpoint {
            direction: Direction::Down,
            port,
            second,
            combine,
            channel: 3,
            exclusive: true,
            value: 0x0123_4567_89ab_cdef,
            mask: 0x1100_aa55_0000_0010,
        },
    }
}
#[test]
fn discovery() {
    let (s, mut c) = world();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.reserve(MISS), Err(Invalid::State.into()));
    assert_eq!(c.nodes(), []);
    let d = c.start(&s).unwrap();
    assert_eq!(d.crosspoints, 2);
    assert_eq!(d.monitors, 4);
    assert_eq!(d.ports, 7);
    assert_eq!(d.domains, 2);
    assert_eq!(d.revision, 2);
    assert_eq!(d.channels, [2, 2, 1, 1]);
    assert_eq!(c.nodes().len(), 10);
    assert_eq!(c.detected(), Some(d));
    assert_eq!(c.start(&s), Err(Invalid::State.into()));
    assert_eq!(
        c.reserve(Event::Cycles(Some(2))),
        Err(Invalid::Domain.into())
    );
    assert_eq!(c.reserve(node(Kind::Hnf, 1, 5)), Err(Invalid::Node.into()));
    assert_eq!(
        c.reserve(Event::all(Kind::Xp, 0xc1)),
        Err(Unsupported::Port.into())
    );
    assert_eq!(
        c.reserve(Event::all(Kind::Xp, 0x1d)),
        Err(Unsupported::Port.into())
    );
    assert_eq!(c.reserve(watch(3, false, 0)), Err(Invalid::Node.into()));
    assert_eq!(c.reserve(filtered(5)), Err(Invalid::Event.into()));
    assert_eq!(c.reserve_group([]), Err(Invalid::Event.into()));
    let h = c.irq_handle().unwrap();
    assert_eq!(h.take_domain(2), Err(Invalid::Domain.into()));
    c.stop(&s).unwrap();
    assert_eq!(c.detected(), None);
    assert_eq!(c.nodes(), []);
}
#[test]
fn occupancy_and_atomic_group() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let first_id = c.reserve(filtered(2)).unwrap();
    let writes = s.with_device(|m, _| m.writes);
    assert_eq!(
        c.reserve_group([MISS, CYCLES, filtered(3)]),
        Err(Invalid::Busy.into())
    );
    assert_eq!(s.with_device(|m, _| m.writes), writes);
    let [second_id, cycles, other] = c.reserve_group([filtered(2), CYCLES, CYCLES]).unwrap();
    assert_eq!(c.reserve(CYCLES), Err(Invalid::Busy.into()));
    s.advance(us(325));
    s.with_device(|m, _| {
        for occupancy in [1, 2, 3] {
            let src = Selector {
                kind: Kind::Hnf,
                event: 15,
                occupancy,
            };
            m.signal(0, 0, src, 123_456);
            m.signal(1, 0, src, 13);
        }
    });
    assert_eq!(c.release(first_id).unwrap(), 123_469);
    let src = Selector {
        kind: Kind::Hnf,
        event: 15,
        occupancy: 2,
    };
    s.with_device(|m, _| m.signal(0, 0, src, 7));
    assert_eq!(
        c.snapshot([second_id, cycles, other]).unwrap(),
        [123_476, 325, 325]
    );
    assert_eq!(c.reserve(filtered(3)), Err(Invalid::Busy.into()));
    c.release(second_id).unwrap();
    let replacement = c.reserve(filtered(3)).unwrap();
    assert_eq!(c.read(first_id), Err(Invalid::Handle.into()));
    assert_eq!(c.read(replacement).unwrap(), 0);
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.live), 0);
}
#[test]
fn reopen_and_restart() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let first = c.reserve(MISS).unwrap();
    s.with_device(|m, _| m.signal(0, 0, selector(Kind::Hnf, 1), 65_534));
    assert_eq!(c.release(first).unwrap(), 65_534);
    let after = c.reserve(MISS).unwrap();
    assert_ne!(first, after);
    s.with_device(|m, _| m.signal(0, 0, selector(Kind::Hnf, 1), 5));
    assert_eq!(c.snapshot([after, after]).unwrap(), [5, 5]);
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    let next = c.reserve(MISS).unwrap();
    assert_eq!(c.read(after), Err(Invalid::Handle.into()));
    assert_eq!(c.read(next).unwrap(), 0);
}
#[test]
fn four_lanes_and_eight_counters() {
    let mut cfg = ModelConfig::default();
    cfg.mesh[1].domain = 0;
    let (s, mut c) = bring_up(cfg);
    let first_id = c.reserve_group([node(Kind::Hnf, 1, 0); 4]).unwrap();
    let second_id = c.reserve_group([node(Kind::Hnf, 1, 8); 4]).unwrap();
    assert_eq!(c.reserve(MISS), Err(Invalid::Busy.into()));
    assert_eq!(
        c.reserve(Event::all(Kind::Hnp, 2)),
        Err(Invalid::Busy.into())
    );
    let overflow = 1 << 47;
    s.with_device(|m, _| {
        m.signal(0, 0, selector(Kind::Hnf, 1), 0xffff);
        m.signal(1, 0, selector(Kind::Hnf, 1), overflow + 5);
    });
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(irq.overflow, [0xf0, 0, 0, 0]);
    assert_eq!(c.on_irq(irq).unwrap(), 4);
    assert_eq!(c.snapshot(first_id).unwrap(), [0xffff; 4]);
    assert_eq!(c.snapshot(second_id).unwrap(), [overflow + 5; 4]);
    c.release(first_id[2]).unwrap();
    assert_eq!(c.reserve(MISS), Err(Invalid::Busy.into()));
    c.release(second_id[3]).unwrap();
    let both = c.reserve(MISS).unwrap();
    s.with_device(|m, _| m.signal(0, 0, selector(Kind::Hnf, 1), 11));
    assert_eq!(c.read(both).unwrap(), 11);
    assert_eq!(s.with_device(|m, _| m.live), 0);
}
#[test]
fn independent_global_numbers() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let [_a, second_id] = c.reserve_group([node(Kind::Hnf, 1, 0), MISS]).unwrap();
    let over = 1 << 47;
    s.with_device(|m, _| {
        m.signal(0, 0, selector(Kind::Hnf, 1), over + 20);
        m.signal(1, 0, selector(Kind::Hnf, 1), over + 8);
    });
    let h = c.irq_handle().unwrap();
    assert!(s.irq_asserted());
    let first = h.take_domain(1).unwrap();
    assert_eq!(first.overflow, [0, 1, 0, 0]);
    assert!(s.irq_asserted());
    assert_eq!(c.on_irq(first).unwrap(), 1);
    let second = h.take_irq().unwrap();
    assert_eq!(second.overflow, [3, 0, 0, 0]);
    assert!(!s.irq_asserted());
    assert_eq!(c.on_irq(second).unwrap(), 2);
    assert_eq!(c.on_irq(second).unwrap(), 2);
    assert_eq!(c.read(second_id).unwrap(), over * 2 + 28);
    assert!(h.take_irq().unwrap().empty());
    assert_eq!(c.on_irq(h.take_irq().unwrap()).unwrap(), 0);
}
#[test]
fn cycle_wrap_and_pause() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let [first_id, second_id] = c.reserve_group([Event::Cycles(Some(1)), CYCLES]).unwrap();
    s.advance(us((1 << 39) + 22));
    let h = c.irq_handle().unwrap();
    let irq = h.take_irq().unwrap();
    assert_eq!(irq.overflow, [256, 256, 0, 0]);
    assert_eq!(c.on_irq(irq).unwrap(), 2);
    c.pause(&s).unwrap();
    s.advance(us(1_000_000));
    let id = c.reserve(MISS).unwrap();
    s.with_device(|m, _| m.signal(1, 0, selector(Kind::Hnf, 1), 140));
    c.resume(&s).unwrap();
    s.advance(us(108));
    assert_eq!(
        c.snapshot([first_id, second_id]).unwrap(),
        [(1 << 39) + 130; 2]
    );
    assert_eq!(c.read(id).unwrap(), 0);
}
#[test]
fn dual_banks_and_device_input() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let [first_id, second_id, r] = c
        .reserve_group([
            Event::all(Kind::Hni, 0x20),
            Event::all(Kind::Hnp, 1),
            Event::all(Kind::Rni, 1),
        ])
        .unwrap();
    s.with_device(|m, _| {
        m.signal(0, 2, selector(Kind::Hnp, 1), 0x2_1234);
        m.signal(0, 2, selector(Kind::Hni, 0x20), 39);
        m.signal(1, 1, selector(Kind::Rni, 1), 12);
    });
    assert_eq!(
        c.snapshot([first_id, second_id, r]).unwrap(),
        [39, 0x2_1234, 12]
    );
    c.release(first_id).unwrap();
    s.with_device(|m, _| m.signal(0, 2, selector(Kind::Hnp, 1), 100));
    assert_eq!(c.release(second_id).unwrap(), 0x2_1234 + 100);
}
#[test]
fn six_ports() {
    for multi in [false, true] {
        let mut cfg = ModelConfig::single(
            (0..6)
                .map(|port| DevicePort {
                    kind: Kind::Hnf,
                    port,
                    device: 3,
                })
                .collect(),
        );
        cfg.multi = multi;
        let (s, mut c) = bring_up(cfg);
        let single = c.reserve(node(Kind::Hnf, 1, 23)).unwrap();
        if !multi {
            assert_eq!(c.reserve(MISS), Err(Invalid::Busy.into()));
        }
        let all = multi.then(|| c.reserve(MISS).unwrap());
        for k in 0..6 {
            s.with_device(|m, _| m.signal(0, k, selector(Kind::Hnf, 1), 100 + k as u64));
        }
        assert_eq!(c.read(single).unwrap(), 105);
        if let Some(id) = all {
            assert_eq!(c.read(id).unwrap(), 615);
        }
    }
}
#[test]
fn watchpoint_conflicts() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let first_id = c.reserve(watch(2, false, 6)).unwrap();
    assert_eq!(c.reserve(watch(2, false, 6)), Err(Invalid::Busy.into()));
    assert_eq!(c.reserve(watch(2, true, 1)), Err(Invalid::Busy.into()));
    let second_id = c.reserve(watch(2, true, 6)).unwrap();
    let x = c.reserve(Event::all(Kind::Xp, 0xa1)).unwrap();
    s.with_device(|m, _| {
        let dtm = m.config().xp(1) + 0x200;
        let pair = dtm + regs::DTM_WP_CONFIG.offset + 2 * regs::WP_STRIDE;
        assert_eq!(m.pair(pair), 0x20306);
        assert_eq!(m.pair(pair + 8), 0x0123_4567_89ab_cdef);
        assert_eq!(m.pair(pair + 16), 0x1100_aa55_0000_0010);
        assert_eq!(m.pair(pair + regs::WP_STRIDE), 0x20116);
        m.hits(0, 2, 2, 100);
        m.hits(1, 2, 2, 200);
        m.hits(1, 2, 3, 199);
        m.crosspoint(0, 0xa1, 71);
        m.crosspoint(1, 0xa1, 22);
    });
    assert_eq!(
        c.snapshot([first_id, second_id, x]).unwrap(),
        [300, 199, 93]
    );
    c.release(first_id).unwrap();
    s.with_device(|m, _| {
        let mask = m.config().xp(0) + 0x200 + regs::DTM_WP_MASK.offset + 2 * regs::WP_STRIDE;
        assert_eq!(m.pair(mask), 0);
        assert_eq!(m.pair(mask - 8), u64::MAX);
    });
}
#[test]
fn perf_provider() {
    let (s, mut c) = bring_up(ModelConfig::default());
    let mut group = perf::Group::new([0x501, 0x300, 0x501].map(|v| Some(perf::Event::Raw(v))));
    group.start(&mut c).unwrap();
    s.advance(us(18));
    s.with_device(|m, _| m.signal(1, 0, selector(Kind::Hnf, 1), 140));
    assert_eq!(group.sample(&mut c).unwrap(), Some([140, 18, 140]));
    group.stop(&mut c).unwrap();
    assert!(group.released());
    assert_eq!(s.with_device(|m, _| m.live), 0);
}
#[test]
fn malformed_tables_no_writes() {
    let cfg = ModelConfig::default();
    let xp = cfg.xp(0);
    for (at, value, expected) in [
        (0, 4, Fault::Topology.into()),
        (8, 1, Unsupported::Part(1).into()),
        (regs::CHILD_INFO.offset, 0x3ff8_0002, Fault::Topology.into()),
        (TABLE, 1, Fault::Topology.into()),
        (TABLE + 8, xp as u64, Fault::Topology.into()),
        (xp + TABLE, xp as u64, Fault::Topology.into()),
        (
            xp + TABLE,
            u64::from(cfg.mapping().bytes),
            Fault::Topology.into(),
        ),
        (xp + regs::DTM_UNIT_INFO.offset, 3, Fault::Topology.into()),
        (cfg.node(0, 1), 0x8000, Unsupported::Class(0x8000).into()),
        (cfg.dtc(1) + regs::DT_PMCR.offset, 1, Fault::Owned.into()),
    ] {
        let (s, mut c) = world_with(cfg.clone());
        s.with_device(|m, _| m.inject(Injection::Pair(at, value)));
        assert_eq!(c.start(&s), Err(expected), "offset {at:x}");
        assert_eq!(c.state(), State::Failed);
        c.stop(&s).unwrap();
        assert_eq!(s.with_device(|m, _| m.writes), 0);
    }
}
#[test]
fn capacity_and_domain_limit() {
    let mut cfg = ModelConfig::default();
    cfg.mesh.push(Crosspoint {
        domain: 3,
        devices: vec![DevicePort::new(Kind::Hnf, 0)],
    });
    let (s, mut c) = world_with(cfg);
    let mut small = Controller::<_, 2, 8, 1>::new(s.mmio(), c.config());
    assert_eq!(small.start(&s), Err(Invalid::Capacity.into()));
    let mut small = Controller::<_, 64, 1, 1>::new(s.mmio(), c.config());
    assert_eq!(small.start(&s), Err(Invalid::Capacity.into()));
    assert_eq!(s.with_device(|m, _| m.writes), 0);
    assert_eq!(c.start(&s).unwrap().domains, 4);
    c.reserve_group([CYCLES; 4]).unwrap();
    assert_eq!(c.reserve(CYCLES), Err(Invalid::Busy.into()));
}
#[test]
fn locked_reset_and_vanish() {
    let (s, mut c) = world();
    s.with_device(|m, _| m.inject(Injection::Lock(true)));
    assert_eq!(c.start(&s), Err(Fault::Control.into()));
    s.with_device(|m, _| m.inject(Injection::Lock(false)));
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    let id = c.reserve(MISS).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.read(id), Err(Error::Gone));
    assert_eq!(c.stop(&s), Err(Error::Gone));
}
proptest! {
    #[test]
    fn bursts(chunks in proptest::collection::vec((0..1u64<<43,0..1u64<<44),1..9)){
        let (s,mut c)=bring_up(ModelConfig::default());
        let ids=c.reserve_group([MISS,node(Kind::Hnf,1,8)]).unwrap();
        let (mut first,mut second)=(0,0);
        for (left,right) in chunks{
            first+=left;
            second+=right;
            s.with_device(|m,_|{
                m.signal(0,0,selector(Kind::Hnf,1),left);
                m.signal(1,0,selector(Kind::Hnf,1),right);
            });
            prop_assert_eq!(c.snapshot(ids).unwrap(),[first+second,second]);
        }
    }
}
