//! The same filtered producer can be provisioned using three wire formats.
use super::{B, PEER, S, begin, stop};
use hw::Window;
use ipa::{
    Ip, Table,
    rule::{self, Action, Attributes, Equation, Header, Route, Rule, Target},
};
use qcom_gsi::Slot;
use qcom_ipa::{
    Buffer, Controller, Invalid,
    modem::{
        Order, Reply, Request,
        filters::{Bank, Encoding, Policy},
    },
    tables::{Key, List},
};
use qcom_ipa_model::{SRAM, fixture as f};
use qmi::{
    Message, Status,
    ipa::{
        self as wire,
        filter::{self as spec, Install, Matches},
    },
    packed::{Array, Words},
};
const POLICY: Policy = Policy {
    encoding: Encoding::Downstream,
    source: f::UP,
    priority: 5,
    first_legacy_id: 600,
};
fn entry() -> spec::Rule {
    spec::Rule {
        family: 0,
        action: 0,
        id: 550,
        hashed: false,
        route: Some(1),
        mux: Some(22),
        matches: Matches {
            bitmap: 0x422,
            protocol: Some(17),
            absolute: [
                Some(spec::Masked {
                    offset: 12,
                    mask: 0xffff_ff00,
                    value: 0xc000_0200,
                }),
                None,
            ],
            ranges: [
                Some(spec::Range {
                    offset: 2,
                    low: 42,
                    high: 57,
                }),
                None,
            ],
            ..Matches::default()
        },
    }
}
fn install(list: &[spec::Rule]) -> Install<'_> {
    Install::new(spec::List::Extended(spec::Rules::new(list)))
}
#[test]
fn held_request_programs_hardware_before_reply_and_notification() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let (mut link, mut client, mut socket) = begin(&s);
    let mut packet = [0; 512];
    let rules = [entry()];
    let n = Install {
        xlat: Some(Words::new(&[0])),
        firewall: Some(Words::new(&[0])),
        ..install(&rules)
    }
    .write(&mut packet, 17)
    .unwrap();
    assert!(socket.post(PEER, &packet[..n]).unwrap());
    assert!(matches!(link.server(&mut socket, &s), Ok(S::Order(_))));
    assert_eq!(link.respond(Status::OK), Err(Invalid::Message.into()));
    let Order::Install(command) = link.order().unwrap() else {
        panic!("order")
    };
    let plan = c.filters(command, POLICY).unwrap();
    let choice = plan.selection(0).unwrap();
    assert!(choice.translated && choice.firewall);
    assert_eq!(choice.rule.mux, Some(22));
    let [bank, v4_hash, v6, v6_hash] = Bank::ALL;
    assert_eq!([v4_hash, v6, v6_hash].map(|v| plan.bytes(v)), [8; 3]);
    let key = plan.key(bank);
    let route = Key {
        table: Table::Route(Ip::V4),
        index: 1,
        hashed: true,
    };
    let routes = [Rule {
        attributes: Attributes {
            id: 4,
            priority: 1,
            retain: true,
            counter: 0,
            target: Target::Route(Route {
                destination: f::LAN,
                header: Header::EMPTY,
            }),
        },
        equations: &[],
    }];
    let mut scratch = [0; 128];
    let routing = List::build(route.table, &routes, &mut scratch, s.alloc(128, 128)).unwrap();
    let filters = plan.build(bank, &mut scratch, s.alloc(128, 128)).unwrap();
    let mut ids = [0];
    let receipt = plan.receipt(&mut ids, &mut [], &mut []).unwrap();
    assert_eq!(receipt.notification.ids.unwrap().get(0), Some(550));
    assert!(socket.outgoing.is_empty());
    s.run(c.install(&s, &mut cmd, route, &routing)).unwrap();
    s.run(c.install(&s, &mut cmd, key, &filters)).unwrap();
    link.respond_filters(receipt.response).unwrap();
    assert!(matches!(link.server(&mut socket, &s), Ok(S::Sent(_))));
    let (_, raw) = socket.outgoing.pop_front().unwrap();
    let response = spec::Response::parse(Message::parse(&raw).unwrap()).unwrap();
    assert_eq!(response.ids.unwrap().get(0), Some(550));
    assert!(matches!(
        s.run(link.call(
            &mut client,
            &s,
            B,
            Request::Installed(receipt.notification),
            |_| {}
        )),
        Ok(Reply::Ack(wire::NOTIFY))
    ));
    let mut bytes = [0; 36];
    bytes[8] = 0x45;
    bytes[17] = 17;
    bytes[20..24].copy_from_slice(&[192, 0, 2, 7]);
    s.with_device(|m, cx| {
        for port in [41u16, 42, 57, 58] {
            bytes[30..32].copy_from_slice(&port.to_be_bytes());
            let hit = m.classify(cx, f::UP, &bytes);
            assert_eq!(
                hit.map(|h| (h.filter.id, h.route.id)),
                (42..=57).contains(&port).then_some((550, 4))
            );
        }
    });
    s.run(c.set_pointer(&s, &mut cmd, key, None)).unwrap();
    s.run(c.set_pointer(&s, &mut cmd, route, None)).unwrap();
    s.run(c.drain(&s, &mut cmd, &mut lan, 86, |_| {})).unwrap();
    drop(filters.into_buffers());
    drop(routing.into_buffers());
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn no_publication_on_bad_selectors_limits_or_geometry() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
    let mut changed = entry();
    changed.matches.bitmap = 0;
    let mut hole = entry();
    hole.matches.absolute.swap(0, 1);
    hole.matches.bitmap = 0x442;
    for invalid in [
        spec::Rule {
            route: Some(3),
            ..entry()
        },
        spec::Rule {
            id: 1023,
            ..entry()
        },
        changed,
        hole,
        spec::Rule {
            family: 2,
            ..entry()
        },
    ] {
        assert!(c.filters(install(&[invalid]), POLICY).is_err());
    }
    assert!(c.filters(install(&[entry(), entry()]), POLICY).is_err());
    let rows = [entry()];
    let req = install(&rows);
    assert!(
        c.filters(
            Install {
                source: Some(u32::from(f::DOWN)),
                ..req
            },
            POLICY
        )
        .is_err()
    );
    assert!(
        c.filters(
            Install {
                ipv4: Some(2),
                ..req
            },
            POLICY
        )
        .is_err()
    );
    assert!(
        c.filters(
            Install {
                xlat: Some(Words::new(&[1])),
                ..req
            },
            POLICY
        )
        .is_err()
    );
    let empty = c.filters(install(&[]), POLICY).unwrap();
    assert!(empty.is_empty());
    assert_eq!(Bank::ALL.map(|v| empty.bytes(v)), [8; 4]);
    let plan = c.filters(req, POLICY).unwrap();
    assert!(plan.receipt(&mut [], &mut [], &mut []).is_err());
    assert!(
        plan.build(Bank::ALL[0], &mut [0; 16], s.alloc(128, 128))
            .is_err()
    );
    assert!(
        plan.build(Bank::ALL[0], &mut [0; 128], s.alloc(64, 128))
            .is_err()
    );
}
#[test]
fn all_sixteen_match_slots_and_hardware_ordered_ipv6_words() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
    let range = spec::Range {
        offset: 1,
        low: 1,
        high: 2,
    };
    let eq = spec::Masked {
        offset: 3,
        mask: u32::MAX,
        value: 7,
    };
    let wide = spec::Wide {
        offset: 24,
        mask: [255; 16],
        value: core::array::from_fn(|i| i as u8),
    };
    let matches = Matches {
        bitmap: u16::MAX,
        tos: Some(9),
        protocol: Some(6),
        traffic: Some(2),
        flow: Some(0x9_1234),
        word: Some((1, 2)),
        half: Some((2, 4)),
        absolute: [Some(eq); 2],
        ranges: [Some(range); 2],
        metadata: Some(eq),
        fragment: true,
        transport: [Some(eq); 2],
        wide: [Some(wide); 2],
    };
    let rows = [spec::Rule {
        family: 2,
        action: 3,
        hashed: true,
        matches,
        ..entry()
    }];
    let req = Install {
        extended: true,
        ..install(&rows)
    };
    let plan = c
        .filters(
            req,
            Policy {
                encoding: Encoding::Qmi,
                ..POLICY
            },
        )
        .unwrap();
    let bank = Bank::ALL[3];
    assert!(plan.bytes(bank) > 128);
    let mut scratch = [0; 256];
    let image = plan.build(bank, &mut scratch, s.alloc(256, 128)).unwrap();
    let (first, tail) = rule::split(image.table(), &scratch[..image.bytes()]).unwrap();
    assert_eq!(tail, [0; 8]);
    let rule = first.unwrap();
    assert_eq!(rule.mask, u16::MAX);
    assert!(matches!(rule.attributes.target,Target::Filter(v) if v.action==Action::Route));
    let equations: Vec<_> = rule.equations.collect();
    assert_eq!(equations.len(), 16);
    assert_eq!(equations[0], Equation::PureAck);
    assert_eq!(equations[2], Equation::Traffic(2));
    assert_eq!(
        equations[3],
        Equation::ipv6(
            true,
            [0x0f0e_0d0c, 0x0b0a_0908, 0x0706_0504, 0x0302_0100],
            [u32::MAX; 4]
        )
    );
    assert_eq!(equations[15], Equation::Fragment);
    let mut ids = [0];
    let r = plan.receipt(&mut ids, &mut [], &mut []).unwrap();
    assert_eq!(r.notification.extended.unwrap().get(0), Some(550));
}
#[test]
fn legacy_id_mapping_and_dual_stack() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let c = Controller::new(s.mmio(), Window::new(s.mmio(), SRAM), f::config(&pipes)).unwrap();
    let rows = [spec::Legacy(spec::Rule {
        family: 3,
        action: 4,
        id: u32::MAX,
        matches: Matches::default(),
        ..entry()
    })];
    let req = Install::new(spec::List::Legacy(Array::new(&rows)));
    let plan = c
        .filters(
            req,
            Policy {
                encoding: Encoding::Qmi,
                ..POLICY
            },
        )
        .unwrap();
    assert_eq!(plan.bytes(Bank::ALL[0]), plan.bytes(Bank::ALL[2]));
    let mut handles = [spec::Handle::default()];
    let mut indices = [spec::Index::default()];
    let r = plan.receipt(&mut [], &mut handles, &mut indices).unwrap();
    assert_eq!(
        r.response.handles.unwrap().get(0),
        Some(spec::Handle {
            id: u32::MAX,
            handle: 600
        })
    );
    assert_eq!(
        r.notification.indices.get(0),
        Some(spec::Index {
            handle: 600,
            index: 0
        })
    );
    assert_eq!(r.notification.ipv4, Some(1));
    assert_eq!(r.notification.ipv6, Some(1));
    assert!(r.notification.ids.is_none());
}
