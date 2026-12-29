//! Independent Ethernet IPv4 fixtures and scatter/gather IPv6 checks.
use eth::{MacAddr, ip as ipv4};
use hw::{BusAddr, DmaBytes, dma::HostDma};
use proptest::prelude::*;
use raw_ip::{
    self as ip, Addresses, Checksum, Error, Fragment, Headers, Packet, Segment, Status, Sum,
    Transport, Version,
};

const ADDR: ipv4::Ipv4Addrs = ipv4::Ipv4Addrs {
    src_mac: MacAddr([1; 6]),
    dst_mac: MacAddr([2; 6]),
    src: [192, 0, 2, 13],
    dst: [198, 51, 100, 23],
};
fn v6(protocol: u8) -> [u8; 40] {
    let mut b = [0; 40];
    b[0] = 0x60;
    b[6] = protocol;
    b[7] = 64;
    for offset in [8, 24] {
        b[offset..offset + 4].copy_from_slice(&[0x20, 1, 0xd, 0xb8]);
    }
    b[23] = 1;
    b[39] = 2;
    b
}
fn ipv6_udp() -> [u8; 48] {
    let mut b = [0; 48];
    b[..40].copy_from_slice(&v6(17));
    b[40..].copy_from_slice(&ipv4::udp_header(53, 5000, 0));
    b
}
#[test]
fn udp6_known_checksum_and_dma_views() {
    let packet = ipv6_udp();
    let payload = HostDma::new(*b"hello", BusAddr(0x8000));
    let mut dst = [0xaa; 56];
    assert_eq!(
        ip::segment(&packet, &DmaBytes(&payload), Segment::SINGLE, &mut dst),
        Ok(53)
    );
    assert_eq!(dst[53..], [0xaa; 3]);
    assert_eq!(dst[4..6], [0, 13]);
    assert_eq!(dst[44..48], [0, 13, 0x4c, 0xd0]);
    assert_eq!(ip::verify(&dst), Ok(Status::Valid));
    let h = Headers::parse(&dst).unwrap();
    assert_eq!(
        (h.version(), h.transport(), h.ports(&dst)),
        (Version::V6, Transport::Udp, Ok((53, 5000)))
    );
    assert_eq!((h.ip_len(), h.transport_len(), h.payload_len()), (40, 8, 5));
    let mut header = packet;
    assert_eq!(ip::rewrite(&mut header, b"hello", Segment::SINGLE), Ok(53));
    assert_eq!(header, dst[..48]);
    dst[46..48].fill(0);
    assert_eq!(ip::verify(&dst), Ok(Status::Transport));
    ip::repair(&mut dst[..53], Checksum::Preserve).unwrap();
    assert_eq!(ip::verify(&dst), Ok(Status::Valid));
    dst[52] ^= 2;
    assert_eq!(ip::verify(&dst), Ok(Status::Transport));
}
#[test]
fn ip4_omitted_and_negative_zero_udp() {
    let mut bytes = [0; 30];
    bytes[0] = 0x45;
    bytes[9] = 17;
    ip::repair(&mut bytes, Checksum::Preserve).unwrap();
    assert_eq!(ip::verify(&bytes), Ok(Status::Absent));
    ip::repair(&mut bytes, Checksum::Full).unwrap();
    let check = [bytes[26], bytes[27]];
    assert_ne!(check, [0; 2]);
    bytes[28..30].copy_from_slice(&check);
    ip::repair(&mut bytes, Checksum::Full).unwrap();
    assert_eq!(bytes[26..28], [255, 255]);
    assert_eq!(ip::verify(&bytes), Ok(Status::Valid));
    bytes[8] ^= 1;
    assert_eq!(ip::verify(&bytes), Ok(Status::Header));
}
#[test]
fn tcp_ack_options_and_link_padding() {
    let mut bytes = [0; 64];
    bytes[0] = 0x46;
    bytes[9] = 6;
    bytes[20..24].copy_from_slice(&[1, 1, 1, 0]);
    bytes[24..44].copy_from_slice(&ipv4::tcp_header(1234, 5678, 1, 3, 0x10, 600));
    bytes[36] = 0x60;
    ip::repair(&mut bytes[..48], Checksum::Full).unwrap();
    assert!(ip::is_tcp_ack(&bytes));
    assert_eq!(ip::verify(&bytes), Ok(Status::Valid));
    for flags in [0, 1, 2, 0x11, 0x18, 0x50, 0x90] {
        bytes[37] = flags;
        assert!(!ip::is_tcp_ack(&bytes));
        assert!(ip::is_tcp_bare(&bytes));
    }
    bytes[37] = 0x10;
    bytes[36] = 0x61;
    assert!(!ip::is_tcp_ack(&bytes));
    bytes[36] = 0x60;
    ip::repair(&mut bytes[..49], Checksum::Full).unwrap();
    assert!(!ip::is_tcp_ack(&bytes));
    assert!(!ip::is_tcp_bare(&bytes));
    bytes[36] = 0x40;
    assert_eq!(Headers::parse(&bytes), Err(Error::Length));
    bytes[36] = 0x60;
    bytes[20..24].copy_from_slice(&[131, 3, 4, 0]);
    assert_eq!(Headers::parse(&bytes), Err(Error::Extension));
    bytes[21] = 0;
    assert_eq!(Headers::parse(&bytes), Err(Error::Length));
}
#[test]
fn tcp_segmentation_wrap_final_flags_and_seed() {
    let mut template = [0; 40];
    template[..20].copy_from_slice(&ipv4::Ipv4Header::new(6, ADDR.src, ADDR.dst, 20).encode());
    template[4..6].copy_from_slice(&u16::MAX.to_be_bytes());
    template[20..].copy_from_slice(&ipv4::tcp_header(1, 2, u32::MAX - 5, 13, 0x99, 14));
    let mut dst = [0; 48];
    let mut part = Segment {
        last: false,
        ..Segment::SINGLE
    };
    ip::segment(&template, b"12345678", part, &mut dst).unwrap();
    assert_eq!(dst[33], 0x90);
    assert_eq!(ip::verify(&dst), Ok(Status::Valid));
    part.id = 1;
    part.offset = 8;
    part.last = true;
    ip::segment(&template, b"abcd", part, &mut dst).unwrap();
    assert_eq!(dst[4..6], [0, 0]);
    assert_eq!(dst[24..28], 2u32.to_be_bytes());
    assert_eq!(dst[33], 0x19);
    assert_eq!(ip::verify(&dst), Ok(Status::Valid));
    part.checksum = Checksum::Partial;
    ip::segment(&template, b"abcd", part, &mut dst).unwrap();
    assert_eq!(
        dst[36..38],
        ipv4::pseudo_sum(ADDR.src, ADDR.dst, 6, 24).to_be_bytes()
    );
}
#[test]
fn ipv6_extension_lengths_and_route_guards() {
    let mut bytes = [0; 84];
    bytes[..40].copy_from_slice(&v6(0));
    bytes[40] = 60;
    bytes[48] = 43;
    bytes[56] = 6;
    bytes[64..].copy_from_slice(&ipv4::tcp_header(3000, 80, 1, 2, 0x10, 500));
    ip::repair(&mut bytes, Checksum::Full).unwrap();
    assert!(ip::is_tcp_ack(&bytes));
    assert_eq!(ip::verify(&bytes), Ok(Status::Valid));
    assert_eq!(Headers::parse(&bytes).unwrap().ip_len(), 64);
    bytes[59] = 1;
    assert_eq!(Headers::parse(&bytes), Err(Error::Extension));
    bytes[59] = 0;
    bytes[50] = 201;
    bytes[51] = 4;
    assert_eq!(Headers::parse(&bytes), Err(Error::Extension));
    bytes[50] = 0;
    bytes[51] = 0;
    bytes[49] = 255;
    assert_eq!(Headers::parse(&bytes), Err(Error::Length));
    bytes[49] = 0;
    bytes[40] = 0;
    assert_eq!(Headers::parse(&bytes), Err(Error::Extension));
}
#[test]
fn first_noninitial_and_atomic_fragments() {
    let mut bytes = [0; 56];
    bytes[..40].copy_from_slice(&v6(44));
    bytes[40] = 17;
    bytes[47] = 8;
    ip::repair(&mut bytes, Checksum::Full).unwrap();
    let h = Headers::parse(&bytes).unwrap();
    assert_eq!(
        h.packet().fragment(),
        Some(Fragment {
            id: 8,
            offset: 0,
            more: false
        })
    );
    bytes[43] = 1;
    assert_eq!(Headers::parse(&bytes), Err(Error::Fragment));
    bytes[40] = 60;
    bytes[43] = 8;
    let p = Packet::parse(&bytes).unwrap();
    assert_eq!(p.fragment().unwrap().offset, 8);
    assert_eq!(p.ip_len(), 48);
    assert_eq!(Headers::parse(&bytes), Err(Error::Fragment));
    let mut v4 = [0; 28];
    v4[0] = 0x45;
    v4[9] = 17;
    ip::repair(&mut v4, Checksum::Full).unwrap();
    v4[6] = 0x20;
    assert_eq!(Headers::parse(&v4), Err(Error::Fragment));
    v4[7] = 8;
    assert_eq!(Packet::parse(&v4).unwrap().fragment().unwrap().offset, 64);
}
#[test]
fn declared_lengths_and_preflight() {
    let mut bytes = ipv6_udp();
    for n in 0..48 {
        assert!(Headers::template(&bytes[..n]).is_err());
    }
    assert!(Headers::parse(&bytes).is_err());
    bytes[5] = 8;
    bytes[45] = 7;
    assert_eq!(Headers::parse(&bytes), Err(Error::Length));
    let mut short = [0xab; 47];
    assert_eq!(
        ip::segment(&bytes, &[], Segment::SINGLE, &mut short),
        Err(Error::Space)
    );
    assert_eq!(short, [0xab; 47]);
    let original = bytes;
    assert_eq!(
        ip::rewrite(&mut bytes, &vec![0; 65528][..], Segment::SINGLE),
        Err(Error::Size)
    );
    assert_eq!(bytes, original);
    let h = Headers::template(&bytes).unwrap();
    assert_eq!(ip::pseudo(&bytes, h, usize::MAX), Err(Error::Size));
    assert_eq!(h.ports(&bytes[..39]), Err(Error::Short));
    assert_eq!(h.packet().addresses(&[]), Err(Error::Short));
}
#[test]
fn long_odd_scatter_and_failed_ranges() {
    let src = vec![0xff; 131_075];
    let mut sum = Sum::default();
    sum.add(&src[..1]);
    sum.add(&[]);
    sum.add(&src[1..]);
    assert_eq!(sum.folded(), 0xff00);
    let previous = sum;
    assert_eq!(sum.range(&src[..], 1, usize::MAX), Err(Error::Short));
    assert_eq!(sum, previous);
}
proptest! {
#[test]
fn ethernet_agrees(payload in proptest::collection::vec(any::<u8>(),0..1024),tcp in any::<bool>()){
let mut frame=[0;1090];
let write=if tcp{ipv4::tcp_frame}else{ipv4::udp_frame};
let n=write(&mut frame,ADDR,3000,443,&payload).unwrap();
let original=&frame[14..n];
prop_assert_eq!(ip::verify(original),Ok(Status::Valid));
let h=Headers::parse(original).unwrap();
prop_assert_eq!(h.packet().addresses(original),Ok(Addresses::V4(ADDR.src,ADDR.dst)));
let mut rebuilt=[0;1090];
ip::segment(original,&payload[..],Segment::SINGLE,&mut rebuilt).unwrap();
prop_assert_eq!(original,&rebuilt[..original.len()]);
}
#[test]
fn checksum_scatter_matches_rfc1071(bytes in proptest::collection::vec(any::<u8>(),0..512),seed in any::<u16>(),at in any::<usize>()){
let mid=at%(bytes.len()+1);
let mut sum=Sum::new(seed);
sum.add(&bytes[..mid]);
sum.range(&bytes[..],mid,bytes.len()-mid).unwrap();
prop_assert_eq!(sum.folded(),ipv4::ones_sum(&bytes,u32::from(seed)));
}
#[test]
fn any_untrusted_prefix(bytes in proptest::collection::vec(any::<u8>(),0..512)){
for h in [Headers::parse(&bytes[..]),Headers::template(&bytes[..])].into_iter().flatten(){
prop_assert!(h.header_len()<=bytes.len());
prop_assert!(h.checksum()+2<=h.header_len());
prop_assert_eq!(h.header_len()+h.payload_len(),h.packet().total());
}
let _=ip::verify(&bytes[..]);
}
}
