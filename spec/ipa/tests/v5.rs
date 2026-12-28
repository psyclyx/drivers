//! IPA 5.5 rule headers and packet status, against hand-packed words.
use hw::{BusAddr, ByteSource};
use ipa::{
    Error, Ip, Table,
    rule::{
        self, Action, Attributes, Equation as E, Filter, Header, Pointer, Route, Rule, Target, v5,
    },
    status::{Exception, Format, Mask, Opcode, Rules, SIZE, Status, Timing, v5 as status},
};
use proptest::prelude::*;
const F: Table = Table::Filter(Ip::V4);
const R: Table = Table::Route(Ip::V6);
const FILTER: Attributes = Attributes {
    target: Target::Filter(Filter {
        action: Action::Exception,
        route: 18,
        pdn: 9,
        metadata: true,
    }),
    id: 0x281,
    priority: 0x12,
    retain: true,
    counter: 0x87,
};
const ROUTE: Attributes = Attributes {
    target: Target::Route(Route {
        destination: 33,
        header: Header {
            system: true,
            context: true,
            offset: 0x360,
        },
    }),
    id: 5,
    priority: 255,
    retain: false,
    counter: 1,
};
#[test]
fn headers_match_packed_words() {
    let filter = 0x0002_u64
        | 18 << 16
        | 0x87 << 24
        | 0x12 << 32
        | 0x281 << 42
        | 3 << 52
        | 9 << 57
        | 1 << 61
        | 1 << 62;
    assert_eq!(v5::encode(FILTER, false, 2), Ok(filter));
    assert_eq!(v5::decode(F, filter), Ok((FILTER, false)));
    let route = 0x8000_u64
        | 33 << 16
        | 1 << 24
        | 255 << 32
        | 1 << 41
        | 5 << 42
        | (0x360 >> 5) << 52
        | 1 << 61
        | 1 << 63;
    assert_eq!(v5::encode(ROUTE, true, 0x8000), Ok(route));
    assert_eq!(v5::decode(R, route), Ok((ROUTE, true)));
    assert_eq!(v5::decode(F, filter | 1 << 63), Err(Error::Reserved));
    assert_eq!(v5::decode(F, filter | 1 << 40), Err(Error::Format));
    assert_eq!(v5::decode(F, filter | 16 << 52), Err(Error::Format));
    let late = Attributes {
        priority: 256,
        ..FILTER
    };
    assert_eq!(v5::encode(late, false, 1), Err(Error::Range));
    assert_eq!(v5::encode(FILTER, false, 0), Err(Error::Range));
}
#[test]
fn list_keeps_the_equations_and_closes_one_aggregate() {
    let icmp = Rule {
        attributes: ROUTE,
        equations: &[E::Protocol(58)],
    };
    let rest = Rule {
        attributes: Attributes { id: 6, ..ROUTE },
        equations: &[],
    };
    let rules = [
        v5::Rule {
            rule: icmp,
            close: true,
        },
        rest.into(),
    ];
    let mut old = [0; 256];
    let mut new = [0x55; 256];
    let n = v5::list(R, &rules, &mut new).unwrap();
    assert_eq!(v5::list_bytes(R, &rules), Ok(n));
    let plain = [icmp, rest].map(|r| Rule {
        attributes: Attributes {
            target: Target::Route(Route {
                destination: 3,
                header: Header::EMPTY,
            }),
            ..r.attributes
        },
        ..r
    });
    assert_eq!(rule::list(R, &plain, &mut old), Ok(n));
    let first = icmp.bytes(R);
    assert_eq!(first, Err(Error::Range), "33 does not fit the 4.x header");
    let first = rules[0].bytes(R).unwrap();
    assert_eq!(new[8..first], old[8..first]);
    let (head, tail) = v5::split(R, &new[..n]).unwrap();
    let view = head.unwrap();
    assert!(view.close);
    let view = view.rule;
    assert_eq!(view.attributes, ROUTE);
    assert!(view.equations.eq([E::Protocol(58)]));
    let (head, tail) = v5::split(R, tail).unwrap();
    assert!(!head.unwrap().close);
    assert!(matches!(v5::split(R, tail), Ok((None, []))));
    assert_eq!(new[n], 0x55);
    assert_eq!(v5::list(R, &rules, &mut new[..n - 1]), Err(Error::Capacity));
    assert_eq!(v5::list(F, &rules, &mut new), Err(Error::Format));
}
#[test]
fn filter_bitmap_starts_at_endpoint_zero() {
    assert_eq!(v5::bitmap(1 << 2 | 1 << 12), 0x1004);
    let mut dst = [0; 16];
    rule::headers(Some(4), &[Pointer::System(BusAddr(0x80))], &mut dst).unwrap();
    assert_eq!(dst[..].u64_at(0), 8);
}
#[test]
fn status_moves_into_the_common_record() {
    let words = [
        1u64 | 32 << 8 | (0x10 | 0x4400 | 0x80) << 16 | 300 << 32 | 2 << 48 | 1 << 59,
        0xdead_beef | 1 << 33 | 0x155 << 36 | 12 << 46 | 0x2aa << 54,
        1 | 7 << 1 | 2 << 14 | 0xf_1234_5678 << 16 | 0x3f << 52 | 0x15 << 58,
        9 | 0x12_3456 << 8 | 1 << 32 | 3 << 33 | 17 << 48 | 5 << 56 | 1 << 63,
    ];
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    let Ok(Status::Packet(Opcode::Packet, p)) = status::read(&bytes[..], 0) else {
        panic!("packet status");
    };
    assert_eq!((p.source(), p.destination(), p.length()), (2, 17, 300));
    assert_eq!(p.exception(), Some(Exception::SoftwareFilter));
    assert_eq!(p.mask(), Mask::TAG | Mask::IPV4);
    assert_eq!(p.tag(), Some(0xf_1234_5678));
    assert_eq!(p.rules.get(Rules::METADATA), 0xdead_beef);
    assert_eq!(p.rules.get(Rules::FILTER_HASH), 1);
    assert_eq!(p.rules.get(Rules::FILTER_ID), 0x155);
    assert_eq!(p.rules.get(Rules::ROUTE_LOCAL), 1);
    assert_eq!(p.rules.get(Rules::ROUTE_HASH), 0);
    assert_eq!(p.rules.get(Rules::UCP), 1);
    assert_eq!(p.rules.get(Rules::TABLE), 12);
    assert_eq!(p.rules.get(Rules::ROUTE_ID), 0x2aa);
    assert_eq!(p.tracking.0 as u16, 1 | 7 << 1 | 2 << 14);
    assert_eq!(p.timing.get(Timing::TIME), 0x12_3456);
    assert_eq!(p.timing.get(Timing::OFFSET), 3);
    assert_eq!(p.timing.get(Timing::SPECIFIC), 5);
    let raw = status::Packet::read(&bytes[..], 0).unwrap();
    assert_eq!(raw.bytes()[..], bytes[..]);
    assert_eq!(raw.mark.get(status::Mark::EGRESS), 0x3f);
    assert_eq!(raw.mark.get(status::Mark::INGRESS), 0x15);
    assert_eq!(status::read(&bytes[1..], 0), Err(Error::Length));
    assert_eq!(status::read(&bytes[..], usize::MAX), Err(Error::Length));
}
#[test]
fn fragment_fields() {
    let words = [
        2u64 | 5 << 8 | 1 << 14 | 1 << 15 | 11 << 16 | 27 << 24 | 0x0102_0304 << 32,
        0x0506_0708 | 2 << 38 | 6 << 40 | 289 << 48,
        0x0908_0706 | 4 << 32 | 261 << 48,
        0x0403_0201 | 33 << 48 | 1 << 63,
    ];
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    let Ok(Status::Fragment(f)) = status::read(&bytes[..], 0) else {
        panic!("fragment status");
    };
    assert_eq!((f.rule, f.source, f.sequence), (5, 11, 27));
    assert!(f.table && f.exception && f.local);
    assert_eq!((f.source_ip, f.destination_ip), (0x0102_0304, 0x0506_0708));
    assert_eq!((f.translation, f.protocol, f.id), (2, 6, 289));
    assert_eq!((f.translated, f.offset, f.checksum), (0x0908_0706, 4, 261));
    assert_eq!((f.metadata, f.destination), (0x0403_0201, 33));
}
#[test]
fn stream_and_limits() {
    let lan = Format {
        endpoint: 17,
        alignment: 4,
        trailer: false,
    };
    let mut bytes = Vec::new();
    for (dst, n) in [(17, 5u16), (22, 9), (17, 8)] {
        let p = status::Packet::new(2, dst, n, None).unwrap();
        bytes.extend(p.bytes());
        if dst == 17 {
            bytes.resize(bytes.len() + usize::from(n).next_multiple_of(4), 0xa5);
        }
    }
    let mut src = &bytes[..];
    let mut sizes = Vec::new();
    while !src.is_empty() {
        let (r, rest) = lan.split_v5(src).unwrap();
        sizes.push(r.packet.len());
        src = rest;
    }
    assert_eq!(sizes, [5, 0, 8]);
    assert_eq!(bytes.len(), 3 * SIZE + 16);
    let far = status::Packet::new(2, 33, 9, None).unwrap();
    assert_eq!(far.common(), Err(Error::Range));
    assert_eq!(
        status::Packet::new(2, 17, 8, Some(status::MAX_TAG + 1)),
        Err(Error::Range)
    );
}
proptest! {
    #[test]
    fn common_fields_survive(source in 0..32u8, dest in 0..32u8, length in any::<u16>(), tag in proptest::option::of(0..=status::MAX_TAG)) {
        let p = status::Packet::new(source, dest, length, tag).unwrap();
        let s = status::read(&p.bytes()[..], 0).unwrap();
        prop_assert_eq!(s.length(dest), length);
        prop_assert_eq!(s.tag(), tag.map(|t| (source, t)));
    }
    #[test]
    fn rejected_words_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..200)) {
        let _ = status::read(&bytes[..], 0);
        let mut src = &bytes[..];
        while let Ok((Some(_), rest)) = v5::split(F, src) {
            prop_assert!(rest.len() < src.len());
            src = rest;
        }
    }
}
