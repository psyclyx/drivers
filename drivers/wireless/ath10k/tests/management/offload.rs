//! Station sleep features retained by the target.
use super::{Inject, Invalid, Owner, R, Role, STA, Sleep, Wait};
use ath10k::{
    Error,
    wmi::{
        Event, Message,
        offload::{
            Action, Actions, Addresses, Arp, Beacon, Change, Gtk, Hardware, Keepalive, Method,
            Multicast, Neighbor, Operation as Op, Refresh,
        },
    },
};
use core::net::{Ipv4Addr, Ipv6Addr};
use eth::MacAddr;
use hw::ByteSource;
use proptest::prelude::*;
use qca_fw::wmi::{Tlvs, Writer};

const V4: Ipv4Addr = Ipv4Addr::new(192, 0, 2, 25);
const V6: Ipv6Addr = Ipv6Addr::new(0x2001, 0xdb8, 0, 0, 0, 0, 0x1122, 0x3344);
const MCAST: MacAddr = MacAddr([0x33, 0x33, 0xff, 0x22, 0x33, 0x44]);

fn encode(op: Op<'_>) -> Vec<u8> {
    let mut b = vec![0xff; 2048];
    let n = op.encode(&mut b, 1).unwrap();
    b.truncate(n);
    b
}
impl Owner {
    fn install(&mut self, op: Op<'_>) {
        self.command(R::Offload(1, op));
    }
}

#[test]
fn base_and_extended_responder_arrays() {
    let mut ns = Neighbor::new(V6);
    ns.mac = Some(STA.mac);
    ns.anycast = true;
    ns.remote = Some(Ipv6Addr::LOCALHOST);
    ns.second = Some(Ipv6Addr::new(0x2001, 0xdb8, 0, 0, 1, 0, 0x1122, 0x3344));
    let mut arp = Arp::new(V4);
    arp.mac = Some(STA.mac);
    arp.remote = Some(Ipv4Addr::new(192, 0, 2, 81));
    let neighbors = [ns, Neighbor::new(V6), ns];
    let cmd = encode(Op::Addresses(Addresses {
        arp: &[arp],
        neighbors: &neighbors,
    }));
    assert_eq!(cmd.u32_at(0), 0x17001);
    let entries = Tlvs::new(&cmd[4..]).collect::<Result<Vec<_>, _>>().unwrap();
    assert_eq!(
        entries
            .iter()
            .map(|t| (t.tag, t.value.len()))
            .collect::<Vec<_>>(),
        [(123, 12), (18, 160), (18, 48), (18, 80)]
    );
    assert_eq!(entries[0].value.u32_at(8), 1);
    let first = Tlvs::find(entries[1].value, 125).unwrap();
    assert_eq!(first.u32_at(0), 15);
    assert_eq!(&first[4..20], &V6.octets());
    assert_eq!(&first[20..36], &ns.second.unwrap().octets());
    assert_eq!(&first[36..52], &MCAST_GROUP);
    assert_eq!(&first[52..68], &Ipv6Addr::LOCALHOST.octets());
    assert_eq!(&first[68..74], &STA.mac.0);
    assert_eq!(&first[74..], &[0; 2]);
    assert_eq!(first, Tlvs::find(entries[3].value, 125).unwrap());
    let primary = Tlvs::find(entries[2].value, 124).unwrap();
    assert_eq!(primary.u32_at(0), 7);
    assert_eq!(primary[4..8], V4.octets());
    assert_eq!(primary[8..12], [192, 0, 2, 81]);
    assert_eq!(entries[2].value[28..], [0; 20]);
    let mut t = Owner::station();
    t.install(Op::Addresses(Addresses {
        arp: &[arp],
        neighbors: &neighbors,
    }));
    t.command(R::Echo(55));
    t.s.with_device(|m, _| {
        let f = &m.radio().ports[&1].filters;
        assert_eq!(f.arp, [V4.octets()]);
        assert_eq!(f.ns, [V6.octets(); 3]);
    });
    t.install(Op::Addresses(Addresses::NONE));
    t.command(R::Echo(56));
    t.s.with_device(|m, _| {
        let f = &m.radio().ports[&1].filters;
        assert_eq!(f.arp, Vec::<[u8; 4]>::new());
        assert_eq!(f.ns, Vec::<[u8; 16]>::new());
    });
}
const MCAST_GROUP: [u8; 16] = [255, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 255, 34, 51, 68];

#[test]
fn keepalive_arp_is_data_in_network_order() {
    let remote = Ipv4Addr::new(192, 0, 2, 9);
    for (method, code) in [
        (Method::Null, 1u32),
        (Method::Response(V4, remote, STA.mac), 2),
        (Method::Loopback, 3),
        (Method::Request(V4), 4),
    ] {
        let b = encode(Op::Keepalive(Keepalive {
            seconds: 23,
            method,
        }));
        assert_eq!(b.u32_at(0), 0x1c005);
        let hdr = Tlvs::find(&b[4..], 127).unwrap();
        assert_eq!(
            [hdr.u32_at(0), hdr.u32_at(4), hdr.u32_at(8), hdr.u32_at(12)],
            [1, 1, code, 23]
        );
        let record = Tlvs::find(&b[4..], 128).unwrap();
        match method {
            Method::Response(..) => {
                assert_eq!(record[..4], V4.octets());
                assert_eq!(record[4..8], remote.octets());
                assert_eq!(record[8..14], STA.mac.0);
            }
            Method::Request(_) => {
                assert_eq!(record[..4], record[4..8]);
                assert_eq!(record[8..14], [255; 6]);
            }
            _ => assert_eq!(record, [0; 16]),
        }
    }
}

#[test]
fn multicast_beacon_and_hw_filters() {
    let mut t = Owner::station();
    let next = MacAddr([1, 0, 0x5e, 0, 0, 2]);
    let mut beacon = Beacon::EMPTY;
    beacon.select(false, 5, true);
    beacon.select(true, 255, true);
    for op in [
        Op::Multicast(Multicast::Address(MCAST, true)),
        Op::Multicast(Multicast::Address(MCAST, false)),
        Op::Multicast(Multicast::List(Change::Set, &[MCAST])),
        Op::Multicast(Multicast::List(Change::Add, &[next])),
        Op::Multicast(Multicast::List(Change::Delete, &[MCAST])),
        Op::Multicast(Multicast::Enhanced(true)),
        Op::Hardware(Hardware::BROADCAST | Hardware::MULTICAST),
        Op::SaQuery(90, 4),
        Op::Keepalive(Keepalive {
            seconds: 45,
            method: Method::Null,
        }),
        Op::Beacon(Some(&beacon)),
        Op::ChannelSwitch(true),
    ] {
        t.install(op);
    }
    t.command(R::Echo(7));
    t.s.with_device(|m, _| {
        let f = &m.radio().ports[&1].filters;
        assert_eq!(f.multicast, [next]);
        assert!(f.enhanced);
        assert_eq!(f.hardware, 3);
        assert_eq!(f.keepalive, Some((1, 45)));
        assert_eq!(f.sa, Some((90, 4)));
        assert_eq!(f.beacon[0], 32);
        assert_eq!(f.beacon[15], 1 << 31);
        assert!(f.switches);
    });
    for op in [
        Op::Multicast(Multicast::List(Change::Clear, &[])),
        Op::Hardware(Hardware::NONE),
        Op::Beacon(None),
        Op::ChannelSwitch(false),
        Op::Keepalive(Keepalive::DISABLED),
    ] {
        t.install(op);
    }
    t.command(R::Echo(8));
    t.s.with_device(|m, _| {
        let f = &m.radio().ports[&1].filters;
        assert_eq!(f.multicast, Vec::<MacAddr>::new());
        assert_eq!(f.hardware, 0);
        assert_eq!(f.keepalive, None);
        assert_eq!(f.beacon, Vec::<u32>::new());
        assert!(!f.switches);
    });
}

#[test]
fn extended_wake_slots_and_categories() {
    let mut t = Owner::station();
    let mut actions = Actions::EMPTY;
    actions.categories[7] = 1 << 30;
    actions.suppressed[254] = 0x00ff_0011;
    let events = [0x4000, 1 << 17, 0, 0];
    t.install(Op::Wake(events, true));
    t.install(Op::NeighborFilter(true));
    t.install(Op::Router(12, Some(120)));
    t.install(Op::Actions(Action::Set, &actions));
    t.command(R::Echo(3));
    t.s.with_device(|m, _| {
        let p = &m.radio().ports[&1];
        assert_eq!(p.events, 0x4000);
        assert_eq!(p.filters.high_events, 1 << 17);
        assert!(p.filters.na);
        assert_eq!(p.filters.router, Some((12, 120)));
        assert_eq!(p.filters.actions[254], 0x00ff_0011);
        assert_eq!(p.patterns, 1 << 12);
    });
    t.install(Op::Wake(events, false));
    t.install(Op::NeighborFilter(false));
    t.install(Op::Router(12, None));
    t.install(Op::Actions(Action::Delete, &actions));
    t.command(R::Echo(4));
    t.s.with_device(|m, _| {
        let p = &m.radio().ports[&1];
        assert_eq!(p.events | p.filters.high_events | p.patterns, 0);
        assert!(!p.filters.na);
        assert_eq!(p.filters.router, None);
        assert_eq!(p.filters.actions[254], 0);
    });
}

#[test]
fn rekey_scratch_status_after_wake_and_failure() {
    let mut t = Owner::station();
    let replay = 0xfedc_ba98_7654_3210;
    let install = Op::Gtk(Gtk::Fils {
        kek: &[0x45; 48],
        kck: &[0x68; 16],
        replay,
    });
    let mut short = [1; 163];
    assert_eq!(install.encode(&mut short, 1), Err(Invalid::Space.into()));
    assert_eq!(short, [1; 163]);
    let msg = encode(install);
    assert_eq!(msg.len(), 164);
    assert_eq!(msg.u64_at(48), replay);
    assert_eq!(msg.u64_at(156), replay);
    let ext = Tlvs::find(Tlvs::find(&msg[4..], 18).unwrap(), 673).unwrap();
    assert_eq!(ext.u32_at(8), 48);
    assert_eq!(ext[60..76], [0; 16]);
    t.install(install);
    assert_eq!(&t.memory.tx[..164], &[0; 164]);
    t.command(R::Echo(1));
    t.suspend(Sleep::Wireless).unwrap();
    t.s.with_device(|m, _| {
        assert!(m.refresh(1, replay + 1));
        assert!(!m.refresh(1, replay + 1));
    });
    t.resume().unwrap();
    t.install(Op::Gtk(Gtk::Status));
    let p = t.mlme.port(1).unwrap();
    assert!(p.rekeying);
    assert_eq!(
        p.refresh,
        Some(Refresh {
            vdev: 1,
            count: 1,
            flags: 0,
            replay: replay + 1
        })
    );
    t.event(0x19002, 73, &[0, 1]);
    t.poll().unwrap();
    assert!(t.mlme.port(1).unwrap().rekey_failed);
    t.install(Op::Gtk(Gtk::Enable {
        kek: &[1; 16],
        kck: &[2; 16],
        replay: 4,
    }));
    assert_eq!(&t.memory.tx[..56], &[0; 56]);
    assert!(!t.mlme.port(1).unwrap().rekey_failed);
    t.install(Op::Gtk(Gtk::Disable));
    t.command(R::Echo(2));
    assert!(!t.mlme.port(1).unwrap().rekeying);
    t.s.with_device(|m, _| assert!(!m.refresh(1, 10)));
}

#[test]
fn gtk_status_timeout_and_late_completion() {
    let mut t = Owner::station();
    t.fault(Inject::DropEvent(0x19001));
    assert!(matches!(
        t.issue(R::Offload(1, Op::Gtk(Gtk::Status))),
        Err(Error::Timeout {
            waiting_for: Wait::Wmi(0x19001),
            ..
        })
    ));
    t.event(0x19001, 59, &[2, 0, 1, 4, 0]);
    t.poll().unwrap();
    assert_eq!(t.mlme.pending(), Some(Wait::Wmi(0x19001)));
    t.event(0x19001, 59, &[1, 0, 4, 20, 1]);
    t.poll().unwrap();
    assert_eq!(t.mlme.pending(), None);
    assert_eq!(
        t.mlme.port(1).unwrap().refresh.unwrap().replay,
        0x1_0000_0014
    );
}

#[test]
fn filter_limits_and_wrong_roles() {
    let neighbors = [Neighbor::new(V6); 17];
    let mut out = [0; 2048];
    for op in [
        Op::Addresses(Addresses {
            arp: &[Arp::new(V4); 3],
            neighbors: &[],
        }),
        Op::Addresses(Addresses {
            arp: &[],
            neighbors: &neighbors,
        }),
        Op::Multicast(Multicast::List(Change::Add, &[MCAST; 241])),
        Op::Multicast(Multicast::List(Change::Set, &[STA.mac])),
        Op::Router(22, None),
        Op::Wake([0; 4], true),
        Op::Wake([0, 1 << 18, 0, 0], true),
        Op::Gtk(Gtk::Fils {
            kek: &[0; 65],
            kck: &[0; 16],
            replay: 0,
        }),
    ] {
        assert_eq!(op.encode(&mut out, 1), Err(Invalid::Parameter.into()));
    }
    let mut t = Owner::new();
    t.command(R::Create(ath10k::wmi::vdev::Interface {
        role: Role::AccessPoint,
        ..STA
    }));
    assert_eq!(
        t.issue(R::Offload(1, Op::Gtk(Gtk::Status))),
        Err(Invalid::State.into())
    );
    assert_eq!(
        t.issue(R::Offload(1, Op::ChannelSwitch(true))),
        Err(Invalid::State.into())
    );
    t.install(Op::Addresses(Addresses {
        arp: &[],
        neighbors: &neighbors[..16],
    }));
    t.install(Op::Multicast(Multicast::List(Change::Set, &[MCAST; 240])));
    t.command(R::Echo(9));
}

#[test]
fn reject_truncated_gtk_report() {
    let mut b = [0; 128];
    let mut writer = Writer::command(&mut b, 0x19001).unwrap();
    writer.words(59, &[1, 0, 0, 0]).unwrap();
    let len = writer.finish();
    assert_eq!(Message::parse(&b[..len]).unwrap().id, 0x19001);
    assert!(Event::parse(&b[..len]).is_err());
}

proptest! {
    #[test]
    fn solicited_node_multicast(tail in any::<u32>()){
        let mut octets=V6.octets();
        octets[12..].copy_from_slice(&tail.to_be_bytes());
        let ns=Neighbor::new(Ipv6Addr::from(octets));
        let group=ns.solicitation.octets();
        prop_assert_eq!(&group[..13],&MCAST_GROUP[..13]);
        prop_assert_eq!(&group[13..],&octets[13..]);
    }
}
#[test]
fn refused_sleep_retains_the_running_interface() {
    use ath10k::{Fault, State};
    let mut t = Owner::station();
    for (mode, id) in [
        (Sleep::Wireless, 0x13004),
        (Sleep::Target(false), 0x11001),
        (Sleep::D0, 0x1300a),
    ] {
        t.fault(Inject::SuspendRejected(9));
        assert_eq!(t.suspend(mode), Err(Fault::Rejected(id, 9).into()));
        assert_eq!(t.c.state(), State::Running);
        assert_eq!(t.mlme.sleeping(), None);
        t.fault(Inject::None);
        t.command(R::Echo(2));
    }
}

#[test]
fn d0_resume_requires_the_specific_disable_ack() {
    let mut t = Owner::station();
    t.suspend(Sleep::D0).unwrap();
    t.s.with_device(|m, _| assert!(m.radio().d0));
    t.fault(Inject::DropEvent(0x13002));
    assert!(matches!(
        t.resume(),
        Err(Error::Timeout {
            waiting_for: Wait::Resume,
            ..
        })
    ));
    t.event(0x13003, 406, &[1]);
    assert!(matches!(
        t.resume(),
        Err(Error::Timeout {
            waiting_for: Wait::Resume,
            ..
        })
    ));
    t.event(0x13002, 326, &[0]);
    assert_eq!(t.resume(), Ok(None));
    t.s.with_device(|m, _| {
        assert!(!m.radio().d0);
        assert_eq!(
            m.radio()
                .commands
                .iter()
                .filter(|&&id| id == 0x1300a)
                .count(),
            2
        );
    });
}

#[test]
fn explicit_dtim_policy_and_early_wake_notice() {
    use ath10k::{
        Engine, Rx,
        wmi::{WakePolicy, WowFlags},
    };
    let mut t = Owner::station();
    t.suspend(Sleep::Policy(WakePolicy {
        pause_interface: true,
        flags: WowFlags::SYSTEM | WowFlags::MOD_DTIM | WowFlags::HTC_WAKE,
        tx_pending: true,
    }))
    .unwrap();
    t.s.with_device(|m, cx| {
        assert_eq!(m.radio().policy, [0, 0x68]);
        m.message(cx, Engine::Event, 0, &[8, 0, 0, 0], None);
    });
    let mut initial = false;
    t.s.run(
        t.mlme
            .resume(&mut t.c, &t.s, &mut t.memory.workspace(), |msg| {
                initial |= msg == Rx::InitialWake;
                Ok(())
            }),
    )
    .unwrap();
    assert!(initial);
    t.s.with_device(|m, _| assert_eq!(m.radio().resume_flags, 1));
}
