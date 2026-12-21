//! Filter, routing and context layout.
use hw::{BusAddr, ByteSource};
use ipa::{
    Error, Ip, Table,
    context::{self, Add, Context, Ethernet, Processing as P, Remove},
    rule::{
        self, Action, Attributes, Equation as E, Filter, Header, Masked, Pointer, Range, Route,
        Rule, Target,
    },
};
use proptest::prelude::*;

const FILTER: Attributes = Attributes {
    target: Target::Filter(Filter {
        action: Action::SourceNat,
        route: 3,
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
        destination: 15,
        header: Header {
            system: true,
            context: true,
            offset: 0x360,
        },
    }),
    id: 0,
    priority: 1023,
    retain: true,
    counter: 255,
};
const F: Table = Table::Filter(Ip::V4);
const R: Table = Table::Route(Ip::V6);
#[test]
fn mixed_address_table() {
    let p = [
        Pointer::Local(8),
        Pointer::System(BusAddr(0x1_0000_0080)),
        Pointer::Local(0xf00),
    ];
    let mask = (1 << 31) | 0x11;
    let mut dst = [0x77; 33];
    assert_eq!(rule::headers(Some(mask), &p, &mut dst), Ok(32));
    assert_eq!(dst[32], 0x77);
    assert_eq!(dst[..].u64_at(0), 0x1_0000_0022);
    assert_eq!(dst[..].u64_at(8), 129);
    assert_eq!(dst[..].u64_at(16), 0x1_0000_0080);
    assert_eq!(dst[..].u64_at(24), 0xf001);
    assert_eq!(rule::filter_offset(mask, 4), Some(16));
    assert_eq!(rule::filter_offset(mask, 5), None);
    let before = dst;
    let bad = [Pointer::Local(0), Pointer::System(BusAddr(0x40))];
    assert_eq!(rule::headers(None, &bad, &mut dst), Err(Error::Alignment));
    assert_eq!(before, dst);
    assert_eq!(rule::header_bytes(Some(mask), 2), Err(Error::Length));
    assert_eq!(Pointer::decode(0x22), Err(Error::Reserved));
}
#[test]
fn ipv4_filter_then_wildcard() {
    let a = [
        E::Range(Range::port(true, 443)),
        E::Protocol(6),
        E::ipv4(false, 0xc000_0200, 0xffff_ff00),
    ];
    let b = [
        Rule {
            attributes: FILTER,
            equations: &a,
        },
        Rule {
            attributes: FILTER,
            equations: &[],
        },
    ];
    let mut dst = [0xcc; 72];
    assert_eq!(rule::list(F, &b, &mut dst), Ok(64));
    assert_eq!(dst[..].u64_at(0), 0x1e81_0812_cc61_0422);
    assert_eq!(&dst[8..16], &[6, 12, 2, 0, 0, 0, 0, 0]);
    assert_eq!(&dst[16..24], &[0, 255, 255, 255, 0, 2, 0, 192]);
    assert_eq!(&dst[24..32], &[187, 1, 187, 1, 0, 0, 0, 0]);
    let (v, rest) = rule::split(F, &dst).unwrap();
    let v = v.unwrap();
    assert_eq!(v.attributes, FILTER);
    assert_eq!(v.equations.collect::<Vec<_>>(), [a[1], a[2], a[0]]);
    let (v, rest) = rule::split(F, rest).unwrap();
    assert_eq!(v.unwrap().mask, 32);
    let (v, rest) = rule::split(F, rest).unwrap();
    assert!(v.is_none());
    assert_eq!(rest, [0xcc; 8]);
}
#[test]
fn all_sixteen_slots_and_reverse_dwords() {
    let m = Masked {
        mask: 0xff,
        value: 0x7a,
    };
    let a = [
        E::PureAck,
        E::Protocol(6),
        E::Traffic(12),
        E::ipv6(false, [1, 2, 3, 4], [5, 6, 7, 8]),
        E::ipv6(true, [56; 4], [u32::MAX; 4]),
        E::Absolute(-2, m),
        E::Absolute(4, m),
        E::Transport(5, m),
        E::Transport(8, m),
        E::Metadata(m),
        E::Range(Range::port(false, 513)),
        E::Range(Range {
            low: 77,
            high: 82,
            offset: 2,
        }),
        E::Exact32(11, 0xdf),
        E::Exact16(16, 14),
        E::Flow(0xe_abcd),
        E::Fragment,
    ];
    let r = Rule {
        attributes: ROUTE,
        equations: &a,
    };
    let mut dst = [0xcc; 152];
    assert_eq!(r.encode(R, &mut dst), Ok(152));
    assert_eq!(dst[..].u64_at(0), 0xfc00_8fff_86ef_ffff);
    assert_eq!(
        &dst[8..24],
        &[0, 6, 12, 8, 24, 254, 4, 5, 8, 0, 2, 11, 16, 0, 0, 0]
    );
    let words = core::array::from_fn::<_, 8, _>(|i| dst[..].u32_at(24 + 4 * i));
    assert_eq!(words, [8, 7, 4, 3, 6, 5, 2, 1]);
    let (v, rest) = rule::split(R, &dst).unwrap();
    let v = v.unwrap();
    assert_eq!(rest.len(), 0);
    assert_eq!(v.attributes, ROUTE);
    assert_eq!(v.equations.collect::<Vec<_>>(), a);
    for i in [8, 21, 142, 149] {
        dst[i] = 1;
        assert_eq!(rule::split(R, &dst).unwrap_err(), Error::Reserved);
        dst[i] = 0;
    }
}
#[test]
fn rejects_bad_selection_and_inconsistent_tail_before_writing() {
    let mut dst = [0x95; 128];
    let good = Rule {
        attributes: FILTER,
        equations: &[E::Fragment],
    };
    for eqs in [
        &[E::Traffic(2)][..],
        &[E::Flow(1)],
        &[E::Range(Range {
            low: 2,
            high: 1,
            offset: 0,
        })],
        &[E::Protocol(1); 2],
        &[E::ipv4(true, 1, 2); 3],
        &[E::PureAck; 17],
    ] {
        assert_eq!(
            rule::list(
                F,
                &[
                    good,
                    Rule {
                        attributes: FILTER,
                        equations: eqs
                    }
                ],
                &mut dst
            ),
            Err(Error::Equation)
        );
        assert_eq!(dst, [0x95; 128]);
    }
    assert_eq!(rule::list(R, &[good], &mut dst), Err(Error::Format));
    assert_eq!(rule::list(F, &[good], &mut dst[..15]), Err(Error::Capacity));
    let raw = ROUTE.encode(16).unwrap().to_le_bytes();
    assert_eq!(rule::split(R, &raw).unwrap_err(), Error::Equation);
    let raw = ROUTE.encode(1).unwrap().to_le_bytes();
    assert_eq!(rule::split(R, &raw).unwrap_err(), Error::Length);
    assert_eq!(
        Header {
            offset: 7,
            ..Header::EMPTY
        }
        .encode(),
        Err(Error::Alignment)
    );
    assert_eq!(
        Header {
            offset: 2048,
            ..Header::EMPTY
        }
        .encode(),
        Err(Error::Range)
    );
}
#[test]
fn processing_context_and_templates() {
    let mut dst = [0xcc; 16];
    let mut used = 0;
    assert_eq!(context::append(&mut dst, &mut used, b"ABC"), Ok(0));
    assert_eq!(context::append(&mut dst, &mut used, b"QMAP"), Ok(4));
    assert_eq!(&dst[..used], b"ABC\0QMAP");
    assert_eq!(
        context::append(&mut dst, &mut used, &[0; 10]),
        Err(Error::Capacity)
    );
    assert_eq!(used, 8);
    let add = Add {
        retained: true,
        input_v6: false,
        output_v6: true,
        second: true,
    };
    let remove = Remove {
        length: 23,
        retained: false,
        size: Some(9),
        little_endian: true,
    };
    let ext = Ethernet {
        input: 14,
        output: 18,
        priority: true,
    };
    for (action, code, word) in [
        (P::Insert, 0, 0),
        (P::Ethernet802, 6, 0),
        (P::ToEthernetIi, 7, 0),
        (P::To802, 8, 0),
        (P::EthernetIi, 9, 0),
        (P::L2tpAdd(add), 10, 13),
        (P::L2tpRemove(remove), 11, 0x1_2617),
        (P::L2tpUdpAdd(add), 12, 13),
        (P::L2tpUdpRemove(remove), 13, 0x1_2617),
        (P::Extended(ext), 14, 0x1_120e),
        (P::Dscp, 16, 0),
    ] {
        let c = Context {
            address: BusAddr(0x1_0000_2000),
            length: 4,
            action,
        }
        .encode()
        .unwrap();
        assert_eq!(&c[..12], &[1, 2, 4, 0, 0, 32, 0, 0, 1, 0, 0, 0]);
        assert_eq!(c[12], if code == 0 { 0 } else { 3 });
        assert_eq!(c[13], u8::from(word != 0));
        assert_eq!(c[..].u16_at(14), code);
        assert_eq!(c[..].u32_at(16), word);
        assert_eq!(&c[20..], &[0; 12]);
    }
}
proptest! {
 #[test]
 fn equation_mask_shapes(mask in any::<u16>(),limit in 0usize..161){
 let mut bytes=[0;160];bytes[0..2].copy_from_slice(&mask.to_le_bytes());
 if let Ok((Some(view),rest))=rule::split(R,&bytes[..limit]){
 let equations=view.equations.collect::<Vec<_>>();prop_assert_eq!(equations.len(),mask.count_ones() as usize);
 let rule=Rule{attributes:view.attributes,equations:&equations};
 let mut written=[1;160];let n=rule.encode(R,&mut written).unwrap();
 prop_assert_eq!(n+rest.len(),limit);prop_assert_eq!(&written[..n],&bytes[..n]);
 }}
 #[test]
 fn arbitrary_records_are_canonical(header in any::<u64>(),data in proptest::collection::vec(any::<u8>(),0..200)){
 let mut bytes=header.to_le_bytes().to_vec();bytes.extend(data);
 if let Ok((Some(v),rest))=rule::split(R,&bytes){
 let equations=v.equations.collect::<Vec<_>>();let rule=Rule{attributes:v.attributes,equations:&equations};
 let mut written=[0;160];let n=rule.encode(R,&mut written).unwrap();
 prop_assert_eq!(n+rest.len(),bytes.len());prop_assert_eq!(&written[..n],&bytes[..n]);
 }}
}
