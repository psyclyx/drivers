//! Program live filter, route, translation and statistics tables.
mod common;
use common::stop;
use hw::{ByteSource, Mmio};
use ipa::{
    Command, Ip, Table,
    command::{Bank, Location, Lookup, Nat, Update},
    rule::{Action, Attributes, Equation, Filter, Header, Pointer, Range, Route, Rule, Target},
    stats::{Counter, Drops, Traffic},
    status::{Rules, Status},
};
use qcom_gsi::Slot;
use qcom_ipa::{
    Area, Buffer, Data, Invalid, regs,
    statistics::{Plan, Sample},
    tables::{Key, List},
};
use qcom_ipa_model::fixture::{self as f, CMD, DOWN, EE, LAN, REMOTE_TX, UP};

const FILTER: Attributes = Attributes {
    target: Target::Filter(Filter {
        action: Action::Route,
        route: 4,
        pdn: 0,
        metadata: false,
    }),
    id: 9,
    priority: 3,
    retain: true,
    counter: 0,
};
const ROUTE: Attributes = Attributes {
    target: Target::Route(Route {
        destination: LAN,
        header: Header::EMPTY,
    }),
    id: 7,
    priority: 5,
    retain: true,
    counter: 2,
};
fn packet(port: u16) -> [u8; 36] {
    let mut v = [0; 36];
    v[8] = 0x45;
    v[17] = 17;
    v[20..24].copy_from_slice(&[192, 0, 2, 22]);
    v[30..32].copy_from_slice(&port.to_be_bytes());
    v
}
#[test]
fn install_classify_withdraw_and_wait_for_retirement() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut scratch = [0; 128];
    let filter = Key {
        table: Table::Filter(Ip::V4),
        index: UP,
        hashed: false,
    };
    let route = Key {
        table: Table::Route(Ip::V4),
        index: 4,
        hashed: true,
    };
    let equations = [
        Equation::Protocol(17),
        Equation::ipv4(false, 0xc000_0200, 0xffff_ff00),
        Equation::Range(Range::port(true, 53)),
    ];
    let matches = [Rule {
        attributes: FILTER,
        equations: &equations,
    }];
    let routes = [Rule {
        attributes: ROUTE,
        equations: &[],
    }];
    let filters = List::build(filter.table, &matches, &mut scratch, s.alloc(128, 128)).unwrap();
    let routing = List::build(route.table, &routes, &mut scratch, s.alloc(128, 128)).unwrap();
    assert!(filters.bytes() > routing.bytes());
    assert!(List::build(filter.table, &matches, &mut scratch, s.alloc(64, 128)).is_err());
    assert!(List::build(route.table, &matches, &mut scratch, s.alloc(128, 128)).is_err());
    assert_eq!(
        s.run(c.install(&s, &mut cmd, filter, &routing)),
        Err(Invalid::Table.into())
    );
    s.run(c.install(&s, &mut cmd, route, &routing)).unwrap();
    s.run(c.install(&s, &mut cmd, filter, &filters)).unwrap();
    let mut tx_slots = [Slot::new(); 8];
    let mut queue = f::group(&s, s.mmio(), 4, [f::ring(&s, pipes[2], &mut tx_slots)]);
    s.run(g.setup(&s, &mut queue)).unwrap();
    s.run(g.start(&s, &mut queue)).unwrap();
    let mut tx_pool = [Buffer::new(s.alloc(64, 64))];
    let mut tx = Data::new(queue, [pipes[2]], &mut tx_pool).unwrap();
    tx.send(&s, 0, 0, &packet(54)).unwrap();
    assert!(tx.poll(&s).unwrap().is_some());
    assert_eq!(lan.poll(&s), Ok(None));
    s.with_device(|m, _| assert_eq!(m.output.pop_front().unwrap().bytes, packet(54)));
    tx.send(&s, 0, 0, &packet(53)).unwrap();
    assert!(tx.poll(&s).unwrap().is_some());
    let done = lan.poll(&s).unwrap().unwrap();
    let frame = lan.frame(done.slot).unwrap();
    let Status::Packet(_, status) = Status::read(&frame, 0).unwrap() else {
        panic!()
    };
    assert_eq!(status.source(), UP);
    assert_eq!(status.destination(), LAN);
    assert_eq!(status.rules.get(Rules::FILTER_ID), 9);
    assert_eq!(status.rules.get(Rules::ROUTE_ID), 7);
    let mut payload = [0; 36];
    frame.read_into(32, &mut payload);
    assert_eq!(payload, packet(53));
    lan.post(&s, 0, 0).unwrap();
    s.run(c.set_pointer(&s, &mut cmd, filter, None)).unwrap();
    s.run(c.set_pointer(&s, &mut cmd, route, None)).unwrap();
    s.run(c.drain(&s, &mut cmd, &mut lan, 96, |_| {})).unwrap();
    s.with_device(|m, cx| assert!(m.classify(cx, UP, &packet(53)).is_none()));
    drop(filters.into_buffers());
    drop(routing.into_buffers());
    s.run(g.release(&s, tx.queue_mut())).unwrap();
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn selective_restart_clears_only_matching_roots() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let pointer = Pointer::Local(0x80);
    for table in qcom_ipa::memory::TABLES {
        let ids = if matches!(table, Table::Filter(_)) {
            [REMOTE_TX, UP]
        } else {
            [1, 4]
        };
        for index in ids {
            for hashed in [false, true] {
                s.run(c.set_pointer(
                    &s,
                    &mut cmd,
                    Key {
                        table,
                        index,
                        hashed,
                    },
                    Some(pointer),
                ))
                .unwrap();
            }
        }
    }
    s.run(c.reset_tables(&s, &mut cmd, EE, true)).unwrap();
    s.with_device(|m, _| {
        for table in qcom_ipa::memory::TABLES {
            for hash in [false, true] {
                let [modem, app] = if matches!(table, Table::Filter(_)) {
                    [REMOTE_TX, UP]
                } else {
                    [1, 4]
                };
                assert_eq!(m.pointer(table, hash, modem), Some(cmd.empty()));
                assert_eq!(m.pointer(table, hash, app), Some(pointer));
            }
        }
    });
    for key in [
        Key {
            table: Table::Filter(Ip::V6),
            index: CMD,
            hashed: false,
        },
        Key {
            table: Table::Route(Ip::V4),
            index: 8,
            hashed: true,
        },
    ] {
        assert_eq!(
            s.run(c.set_pointer(&s, &mut cmd, key, Some(pointer))),
            Err(Invalid::Table.into())
        );
    }
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn nat_index_and_connection_update_readback() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let local = |pos| Location::local(u32::from(c.local(Area::Nat, pos, 16).unwrap()));
    let rules = Lookup {
        table: 1,
        base: local(0),
        extra: local(64),
        entries: 1,
        collisions: 1,
    };
    let nat = Nat {
        rules,
        index: local(96),
        extra: local(112),
        pdn: u32::from(c.local(Area::Pdn, 0, 16).unwrap()),
    };
    let track = Lookup {
        base: local(128),
        extra: local(128),
        entries: 1,
        collisions: 0,
        table: 3,
    };
    let commands = [
        Command::Nat(nat),
        Command::Update(Update::new(rules, Bank::Nat, 1, 2, 0x32).unwrap()),
        Command::Update(Update::new(rules, Bank::NatExtra, 0, 14, 0xabcd).unwrap()),
        Command::Update(Update::new(rules, Bank::Index, 1, 0, 0x24).unwrap()),
        Command::Update(Update::new(rules, Bank::IndexExtra, 0, 2, 0x9a).unwrap()),
        Command::Track(track),
        Command::Update(Update::new(track, Bank::Track, 1, 6, 0x7342).unwrap()),
    ];
    s.run(c.write(&s, &mut cmd, Area::Nat, 0, &[0; 256]))
        .unwrap();
    s.run(cmd.execute(&s, c.config().timeouts.transfer, &commands))
        .unwrap();
    s.run(c.read(&s, &mut cmd, Area::Nat, 0, 256, false))
        .unwrap();
    let (b, bytes) = cmd.readback().unwrap();
    assert_eq!(bytes, 256);
    assert_eq!(b.u16_at(34), 0x32);
    assert_eq!(b.u16_at(78), 0xabcd);
    assert_eq!(b.u16_at(100), 0x24);
    assert_eq!(b.u16_at(114), 0x9a);
    assert_eq!(b.u16_at(198), 0x7342);
    assert!(
        s.run(c.read(&s, &mut cmd, Area::Nat, 128, 129, false))
            .is_err()
    );
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn sparse_tether_snapshot_does_not_clear_headers() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut rows = [0; 32];
    rows[UP as usize] = (1 << LAN) | (1 << DOWN);
    rows[REMOTE_TX as usize] = 1 << DOWN;
    let plan = Plan::Tethering(&rows);
    let mut scratch = [0; 88];
    assert_eq!(plan.transfer(), Ok((16, 72)));
    assert!(
        s.run(c.statistics(&s, &mut cmd, plan, &mut scratch[..87]))
            .is_err()
    );
    s.run(c.statistics(&s, &mut cmd, plan, &mut scratch))
        .unwrap();
    let at = usize::from(c.local(Area::Tether, 0, 88).unwrap());
    assert_eq!(s.mmio().read(regs::STAT_TETHERING_BASE), at as u32);
    assert_eq!(
        s.mmio().read(regs::STAT_TETHERING_MASK),
        (1 << UP) | (1 << REMOTE_TX)
    );
    let expected = Traffic {
        ipv4_bytes: 0x1_0000_1234,
        ipv4_packets: 4,
        ipv6_packets: 7,
        ipv6_bytes: 200,
    };
    s.with_device(|m, _| {
        let entry = &mut m.sram[at + 40..at + 64];
        entry[..8].copy_from_slice(&expected.ipv4_bytes.to_le_bytes());
        entry[8..12].copy_from_slice(&4u32.to_le_bytes());
        entry[12..16].copy_from_slice(&7u32.to_le_bytes());
        entry[16..].copy_from_slice(&200u64.to_le_bytes());
    });
    s.run(c.sample(&s, &mut cmd, plan, true)).unwrap();
    assert_eq!(
        cmd.decode(plan, UP, Some(DOWN)),
        Ok(Sample::Traffic(expected))
    );
    assert!(cmd.decode(plan, UP, None).is_err());
    assert!(cmd.decode(plan, REMOTE_TX, Some(LAN)).is_err());
    s.with_device(|m, _| assert_eq!(&m.sram[at..at + 88], scratch));
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn quotas_drops_and_numbered_filter_counters() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let quota = Plan::Quota((1 << UP) | (1 << DOWN));
    s.run(c.statistics(&s, &mut cmd, quota, &mut [])).unwrap();
    s.run(c.write(&s, &mut cmd, Area::ApQuota, 24, &9u64.to_le_bytes()))
        .unwrap();
    s.run(c.sample(&s, &mut cmd, quota, false)).unwrap();
    assert_eq!(
        cmd.decode(quota, DOWN, None),
        Ok(Sample::Traffic(Traffic {
            ipv4_bytes: 9,
            ipv4_packets: 0,
            ipv6_bytes: 0,
            ipv6_packets: 0
        }))
    );
    assert!(cmd.decode(quota, CMD, None).is_err());
    let drops = Plan::Drops(1 << DOWN);
    s.run(c.statistics(&s, &mut cmd, drops, &mut [])).unwrap();
    assert!(cmd.readback().is_err());
    s.run(c.write(
        &s,
        &mut cmd,
        Area::Drops,
        0,
        &((7u64 << 40) | 0xea).to_le_bytes(),
    ))
    .unwrap();
    s.run(c.sample(&s, &mut cmd, drops, true)).unwrap();
    assert_eq!(
        cmd.decode(drops, DOWN, None),
        Ok(Sample::Drops(Drops {
            bytes: 234,
            packets: 7
        }))
    );
    let plan = Plan::Rules(32);
    let counter = Counter {
        hash: 1,
        packets: 57,
        bytes: 200,
    };
    s.run(c.statistics(&s, &mut cmd, plan, &mut [])).unwrap();
    s.run(c.write(&s, &mut cmd, Area::Counters, 496, &counter.encode()))
        .unwrap();
    s.run(c.sample(&s, &mut cmd, plan, true)).unwrap();
    assert_eq!(cmd.decode(plan, 32, None), Ok(Sample::Counter(counter)));
    assert!(cmd.decode(plan, 0, None).is_err());
    for r in [
        regs::STAT_FILTER_IPV4_BASE,
        regs::STAT_FILTER_IPV6_BASE,
        regs::STAT_ROUTER_IPV4_BASE,
        regs::STAT_ROUTER_IPV6_BASE,
    ] {
        assert_eq!(
            s.mmio().read(r),
            u32::from(c.local(Area::Counters, 0, 16).unwrap())
        );
    }
    for invalid in [
        Plan::Quota(0),
        Plan::Drops(1 << UP),
        Plan::Rules(0),
        Plan::Rules(33),
        Plan::Quota(1 << 31),
    ] {
        assert!(s.run(c.statistics(&s, &mut cmd, invalid, &mut [])).is_err());
    }
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
