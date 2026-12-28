//! Rule headers, table bitmaps and the split tuple registers.
use super::*;
use hw::ByteSource;
use ipa::{
    Ip, Table,
    rule::{Action, Attributes, Equation, Filter, Header, Range, Route, Rule, Target, v5 as wire},
    status::{Rules, Status},
};
use qcom_ipa::{
    Tuple,
    statistics::{Plan, Sample},
    tables::{Key, List},
};
pub(super) const FILTER4: Table = Table::Filter(Ip::V4);
const ROUTE4: Table = Table::Route(Ip::V4);
const FILTER: Attributes = Attributes {
    target: Target::Filter(Filter {
        action: Action::Route,
        route: 12,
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
        destination: LAN.id,
        header: Header::EMPTY,
    }),
    id: 7,
    priority: 5,
    retain: true,
    counter: 2,
};
const PORTS: Tuple = Tuple(Tuple::SRC_PORT.0 | Tuple::DST_PORT.0);
fn packet(port: u16) -> [u8; 36] {
    let mut v = [0; 36];
    v[8] = 0x45;
    v[17] = 17;
    v[20..24].copy_from_slice(&[192, 0, 2, 22]);
    v[30..32].copy_from_slice(&port.to_be_bytes());
    v
}

#[test]
fn an_uplink_packet_follows_filter_and_route_to_the_host() {
    exercise(|s, c, _, p| {
        let filter = Key {
            table: FILTER4,
            index: WAN_UP.id,
            hashed: false,
        };
        let route = Key {
            table: ROUTE4,
            index: 12,
            hashed: true,
        };
        let equations = [
            Equation::Protocol(17),
            Equation::Range(Range::port(true, 53)),
        ];
        let rule = Rule {
            attributes: FILTER,
            equations: &equations,
        };
        let matches = [wire::Rule { rule, close: true }];
        let routes = [wire::Rule::from(Rule {
            attributes: ROUTE,
            equations: &[],
        })];
        let mut scratch = [0; 128];
        let filters = List::build_v5(FILTER4, &matches, &mut scratch, s.alloc(128, 128)).unwrap();
        let routing = List::build_v5(ROUTE4, &routes, &mut scratch, s.alloc(128, 128)).unwrap();
        // The 4.11 rule word means something else here.
        let old = List::build(FILTER4, &[rule], &mut scratch, s.alloc(128, 128)).unwrap();
        assert_eq!(
            s.run(c.install(s, &mut p.cmd, filter, &old)),
            Err(Invalid::Table.into())
        );
        s.run(c.install(s, &mut p.cmd, route, &routing)).unwrap();
        s.run(c.install(s, &mut p.cmd, filter, &filters)).unwrap();
        s.with_device(|m, _| {
            let flush = m
                .writes
                .iter()
                .filter(|&&(at, v)| at == v5::FILT_ROUT_CACHE_FLUSH.offset && v & 0x11 == 0x11);
            assert!(flush.count() >= 2);
        });
        p.up.send(s, 0, 0, &packet(53)).unwrap();
        assert!(p.up.poll(s).unwrap().is_some());
        let done = p.lan.poll(s).unwrap().unwrap();
        let frame = p.lan.frame(done.slot).unwrap();
        let Status::Packet(_, status) = ipa::status::v5::read(&frame, 0).unwrap() else {
            panic!("status")
        };
        assert_eq!((status.source(), status.destination()), (WAN_UP.id, LAN.id));
        assert_eq!(status.rules.get(Rules::FILTER_ID), 9);
        assert_eq!(status.rules.get(Rules::ROUTE_ID), 7);
        let format = c.config().pipe(LAN.id).unwrap().local().unwrap();
        let format = format.format(LAN.id).unwrap();
        let bodies: Vec<_> = frame
            .records_for(format, c.version())
            .map(|r| r.unwrap().packet.len())
            .collect();
        assert_eq!(bodies, [36]);
        p.lan.post(s, 0, 0).unwrap();
        for key in [filter, route] {
            s.run(c.set_pointer(s, &mut p.cmd, key, None)).unwrap();
        }
        s.run(c.drain(s, &mut p.cmd, &mut p.lan, 96, |_| {}))
            .unwrap();
    });
}

#[test]
fn a_priority_above_the_eight_bit_field_is_refused() {
    let s = f::system(&f::pipes());
    let mut scratch = [0; 128];
    let rules = [wire::Rule::from(Rule {
        attributes: Attributes {
            priority: 256,
            ..FILTER
        },
        equations: &[],
    })];
    assert!(List::build_v5(FILTER4, &rules, &mut scratch, s.alloc(128, 128)).is_err());
}

#[test]
fn tuple_masks_and_statistics_use_the_moved_registers() {
    exercise(|s, c, _, p| {
        let filter = at(v5::ENDP_FILTER_CACHE_CFG, WAN_UP.id);
        let route = at(v5::ENDP_ROUTER_CACHE_CFG, 5);
        c.tuple(WAN_UP.id, Some(PORTS), None).unwrap();
        c.tuple(5, None, Some(PORTS)).unwrap();
        let m = s.mmio();
        assert_eq!(m.read(filter), u32::from(PORTS.0));
        assert_eq!(m.read(route), u32::from(PORTS.0));
        assert_eq!(m.read(at(v5::ENDP_ROUTER_CACHE_CFG, WAN_UP.id)), 0);
        assert!(c.tuple(WAN_UP.id, Some(Tuple(128)), None).is_err());

        m.write(v5::STAT_QUOTA_MASK.at(1, 8), 0xffff);
        let quota = Plan::Quota(1 << WAN_UP.id | 1 << WAN_DOWN.id);
        s.run(c.statistics(s, &mut p.cmd, quota, &mut [])).unwrap();
        s.run(c.sample(s, &mut p.cmd, quota, true)).unwrap();
        assert!(matches!(
            p.cmd.decode(quota, WAN_DOWN.id, None),
            Ok(Sample::Traffic(_))
        ));
        assert_eq!(m.read(v5::STAT_QUOTA_MASK), 1 << 2 | 1 << 24);
        // The upper bank would count into memory the plan did not reserve.
        assert_eq!(m.read(v5::STAT_QUOTA_MASK.at(1, 8)), 0);
        assert_eq!(
            m.read(v5::STAT_QUOTA_BASE),
            u32::from(c.local(Area::ApQuota, 0, 8).unwrap())
        );
    });
}
