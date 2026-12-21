//! LAN status arrays and transfer boundaries.
use hw::ByteSource;
use ipa::{
    Error, MAX_TAG, MISS,
    status::{Exception, Format, Fragment, Mask, Opcode, Packet, Rules, Status, Summary, Tracking},
};
use proptest::prelude::*;
const LAN: Format = Format {
    endpoint: 7,
    alignment: 4,
    trailer: true,
};
#[test]
fn complete_aggregate() {
    let tag = Packet::new(2, 7, 1, Some(0x5_6000_8000)).unwrap();
    let mut bytes = tag.bytes().to_vec();
    bytes.extend([0; 12]);
    let foreign = Packet::new(5, 9, 65000, None).unwrap();
    bytes.extend(foreign.bytes());
    let mut own = Packet::new(27, 7, 5, None).unwrap();
    own.summary = own.summary.with(Summary::MASK, 0x80);
    own.tracking = Tracking(0x1_0000);
    bytes.extend(own.bytes());
    bytes.extend(*b"hello\0\0\0");
    bytes.extend([3; 8]);
    let mut records = LAN.records(&bytes);
    let first = records.next().unwrap().unwrap();
    assert_eq!(first.status.tag(), Some((2, 0x5_6000_8000)));
    assert!(!first.status.deliver(7));
    assert_eq!(first.packet.len(), 1);
    let next = records.next().unwrap().unwrap();
    assert_eq!(next.status.length(7), 0);
    assert_eq!(next.trailer.len(), 0);
    assert_eq!(next.status.length(9), 65000);
    let last = records.next().unwrap().unwrap();
    assert!(last.status.deliver(7));
    assert_eq!(last.status.tag(), None);
    assert_eq!(last.packet, b"hello");
    assert_eq!(last.trailer, [3; 8]);
    assert!(records.next().is_none());
    assert_eq!(
        LAN.records(&bytes[..bytes.len() - 1])
            .last()
            .unwrap()
            .unwrap_err(),
        Error::Length
    );
}
#[test]
fn frag_status_has_a_distinct_layout() {
    let bytes = [
        2, 0x83, 0x34, 27, 4, 3, 2, 1, 8, 7, 6, 5, 0x80, 6, 33, 1, 6, 7, 8, 9, 9, 0x58, 5, 1, 1, 2,
        3, 4, 0, 0, 0, 0,
    ];
    let s = Status::read(&bytes[..], 0).unwrap();
    assert_eq!(
        s,
        Status::Fragment(Fragment {
            rule: 3,
            table: true,
            source: 20,
            exception: true,
            sequence: 27,
            source_ip: 0x0102_0304,
            destination_ip: 0x0506_0708,
            translation: 2,
            protocol: 6,
            id: 289,
            translated: 0x0908_0706,
            local: true,
            offset: 4,
            destination: 11,
            checksum: 261,
            metadata: 0x0403_0201
        })
    );
    assert_eq!(LAN.span(s), Ok((0, 32)));
    assert_eq!(s.tag(), None);
    assert!(!s.deliver(11));
}
#[test]
fn drop_exception_miss_and_tag_semantics() {
    let mut p = Packet::new(0, 7, 200, None).unwrap();
    p.rules = Rules(0).with(Rules::ROUTE_ID, u64::from(MISS));
    assert!(!Status::Packet(Opcode::Packet, p).deliver(7));
    p.summary = p.summary.with(Summary::EXCEPTION, 64);
    assert_eq!(p.exception(), Some(Exception::Tracking));
    p.summary = p.summary.with(Summary::MASK, u64::from(Mask::IPV4.0));
    assert_eq!(p.exception(), Some(Exception::Nat));
    for op in [Opcode::Packet, Opcode::Suspended, Opcode::Second] {
        assert!(Status::Packet(op, p).deliver(7));
    }
    for op in [Opcode::Log, Opcode::Dropped, Opcode::Decompression] {
        assert!(!Status::Packet(op, p).deliver(7));
    }
    p.summary = p.summary.with(Summary::EXCEPTION, 1);
    assert!(!Status::Packet(Opcode::Packet, p).deliver(7));
    assert_eq!(Status::read(&[0; 32][..], 0), Err(Error::Opcode));
    assert_eq!(Status::read(&[0; 32][..], usize::MAX), Err(Error::Length));
    assert_eq!(Packet::new(1, 2, 0, Some(MAX_TAG + 1)), Err(Error::Range));
    assert_eq!(
        Format {
            alignment: 3,
            ..LAN
        }
        .span(Status::Packet(Opcode::Packet, p)),
        Err(Error::Format)
    );
}
proptest! {
#[test]
fn fields_and_packet_bounds(source in 0..32u8,dest in 0..32u8,length in any::<u16>(),tag in proptest::option::of(0..=MAX_TAG)){
let p=Packet::new(source,dest,length,tag).unwrap();let bytes=p.bytes();let s=Status::read(&bytes[..],0).unwrap();
prop_assert_eq!(s,Status::Packet(Opcode::Packet,p));prop_assert_eq!(s.tag(),tag.map(|t|(source,t)));prop_assert_eq!(bytes[..].u16_at(4),length);
let (n,span)=Format{endpoint:dest,..LAN}.span(s).unwrap();
prop_assert_eq!(n,usize::from(length));prop_assert_eq!(span,32+n.next_multiple_of(4)+if n==0 {0}else{8});
}
#[test]
fn iterator_always_advances(source in proptest::collection::vec(any::<u8>(),0..130),alignment in any::<u8>()){
let f=Format{alignment,..LAN};let mut at=0;let mut failed=false;
for result in f.records(&source){
prop_assert!(!failed);if let Ok(v)=result {at+=f.span(v.status).unwrap().1;prop_assert!(at<=source.len());}
else {failed=true;}
}
prop_assert!(failed || at==source.len());
}}
