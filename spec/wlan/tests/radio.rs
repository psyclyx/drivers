//! Radiotap receive metadata and A-MSDU packing.
use proptest::prelude::*;
use wlan::{
    Band, Error, Width,
    frame::{Aggregate, AggregateBuilder, Msdu},
    radiotap::{Encoding, Flags, Packet, Status},
};

fn header(masks: &[u32], payload: &[u8]) -> Vec<u8> {
    let bytes = (4 + 4 * masks.len() + payload.len()) as u16;
    let mut data = vec![0, 0];
    data.extend_from_slice(&bytes.to_le_bytes());
    for m in masks {
        data.extend_from_slice(&m.to_le_bytes());
    }
    data.extend_from_slice(payload);
    data
}
#[test]
fn timestamp_rx_status_and_frame_padding() {
    let bits = 0x0008_486f;
    let mut data = 0x0123_4567_89ab_cdefu64.to_le_bytes().to_vec();
    data.extend_from_slice(&[
        0x32, 12, 0x3c, 0x14, 0x40, 1, 0xc4, 0xa5, 3, 0, 0, 0, 7, 5, 15,
    ]);
    let mut packet = header(&[bits], &data);
    let mut frame = [0u8; 28];
    frame[0] = 0x88;
    frame[24] = 7;
    frame[26..].fill(0xff);
    packet.extend(frame);
    packet.extend(b"payload");
    packet.extend([9, 8, 7, 6]);
    let p = Packet::parse(&packet).unwrap();
    assert_eq!(p.status.tsf, Some(0x0123_4567_89ab_cdef));
    assert!(!p.status.corrupt());
    assert!(
        p.status
            .flags
            .contains(Flags::FCS | Flags::SHORT | Flags::PAD)
    );
    assert_eq!(p.status.channel().unwrap().band(), Band::Ghz5);
    assert_eq!(p.status.frequency, Some(5180));
    assert_eq!(p.status.legacy, Some(12));
    assert_eq!(
        (p.status.signal, p.status.noise, p.status.antenna),
        (Some(-60), Some(-91), Some(3))
    );
    let rate = p.status.rate.unwrap();
    assert_eq!(
        (rate.encoding, rate.mcs, rate.streams),
        (Encoding::Ht, Some(15), Some(2))
    );
    assert_eq!((rate.width, rate.guard_ns), (Some(Width::Mhz40), Some(400)));
    assert_eq!(p.frame.header(), &frame[..26]);
    assert_eq!(p.frame.qos(), Some(7));
    assert_eq!(p.frame.payload(), b"payload");
    assert_eq!(p.fcs, Some(0x0607_0809));
}
#[test]
fn extensions_vendor_skip_and_namespace_reset() {
    let mut p = vec![0x40, 0, 1, 2, 3, 0, 3, 0, 8, 7, 6, 0];
    p.extend([0xe2, 1]);
    let h = header(&[0xc000_0002, 0xa000_0001, 0x822], &p);
    let (status, tail) = Status::parse(&h).unwrap();
    assert!(tail.is_empty() && status.corrupt());
    assert_eq!((status.signal, status.antenna), (Some(-30), Some(1)));
    let mut high = vec![0; 4];
    high.extend(99u64.to_le_bytes());
    let h = header(&[0x8000_0001, 0], &high);
    assert_eq!(Status::parse(&h).unwrap().0.tsf, Some(99));
}
#[test]
fn aggregate_vht_and_he() {
    let mut fields = vec![1, 2, 3, 4, 0x2c, 0, 0x5a, 0];
    fields.extend([0x44, 0, 4, 11, 0x92, 0, 0, 0, 0, 0, 0, 0]);
    let h = header(&[0x0030_0000], &fields);
    let status = Status::parse(&h).unwrap().0;
    let agg = status.ampdu.unwrap();
    assert_eq!((agg.reference, agg.crc), (0x0403_0201, Some(0x5a)));
    let rate = status.rate.unwrap();
    assert_eq!(
        (rate.encoding, rate.mcs, rate.streams),
        (Encoding::Vht, Some(9), Some(2))
    );
    assert_eq!(
        (rate.width, rate.guard_ns),
        (Some(Width::Mhz160), Some(400))
    );
    let h = header(&[0x0080_0000], &[32, 64, 2, 0, 0, 11, 0, 0, 0x22, 0, 3, 0]);
    let rate = Status::parse(&h).unwrap().0.rate.unwrap();
    assert_eq!(
        (rate.encoding, rate.mcs, rate.streams),
        (Encoding::He, Some(11), Some(3))
    );
    assert_eq!(
        (rate.width, rate.guard_ns),
        (Some(Width::Mhz80), Some(3200))
    );
}
#[test]
fn tlv_skip_and_malformed_headers() {
    let h = header(
        &[1 << 28],
        &[86, 0, 3, 0, 1, 2, 3, 0, 5, 0, 1, 0, 0xc0, 0, 0, 0],
    );
    assert_eq!(Status::parse(&h).unwrap().0.signal, Some(-64));
    for bad in [
        header(&[1 << 28], &[3, 0, 1, 0, 1, 0, 0, 0]),
        header(&[1 << 30], &[0, 1, 2, 3, 12, 0, 1]),
        header(&[1 << 31], &[]),
        header(&[1], &[0; 7]),
        header(&[1 << 25], &[]),
        header(&[1 << 28], &[9]),
        header(&[1 << 28], &[9, 0, 2, 0, 1, 2]),
    ] {
        assert!(Status::parse(&bad).is_err());
    }
    assert_eq!(Status::parse(&[0; 8]), Err(Error::Malformed));
    assert_eq!(Status::parse(&[1; 8]), Err(Error::Unsupported));
    assert_eq!(Packet::parse(&header(&[2], &[16])), Err(Error::Short));
    let h = header(&[1 << 14], &[2, 0]);
    assert!(Status::parse(&h).unwrap().0.corrupt());
}
#[test]
fn transactional_aggregate_append() {
    let mut data = [0xaa; 49];
    let mut b = AggregateBuilder::new(&mut data);
    let one = Msdu {
        destination: [2; 6],
        source: [4; 6],
        body: b"abc",
    };
    b.push(one).unwrap();
    assert_eq!(b.bytes().len(), 17);
    let mut ethernet = [0x77; 21];
    ethernet[..6].fill(2);
    ethernet[6..12].fill(4);
    ethernet[12..14].copy_from_slice(&0x0800u16.to_be_bytes());
    b.ethernet(&ethernet).unwrap();
    assert_eq!(b.bytes().len(), 49);
    assert_eq!(&b.bytes()[17..20], &[0; 3]);
    assert_eq!(b.push(one), Err(Error::Space));
    let mut parts = Aggregate::new(b.finish().unwrap()).unwrap();
    assert_eq!(parts.next(), Some(one));
    let mut dst = [0; 21];
    assert_eq!(parts.next().unwrap().ethernet(&mut dst), Ok(21));
    assert_eq!(dst, ethernet);
    assert_eq!(parts.next(), None);
}
#[test]
fn reject_invalid_subframes() {
    let mut dst = [0; 64];
    let mut b = AggregateBuilder::new(&mut dst);
    let bad = Msdu {
        destination: [0xaa, 0xaa, 3, 0, 0, 0],
        source: [8; 6],
        body: b"x",
    };
    assert_eq!(b.push(bad), Err(Error::Malformed));
    assert_eq!(
        b.push(Msdu {
            destination: [2; 6],
            body: &[],
            ..bad
        }),
        Err(Error::Malformed)
    );
    assert_eq!(b.ethernet(&[0; 14]), Err(Error::Unsupported));
    assert_eq!(b.ethernet(&[0; 13]), Err(Error::Short));
    assert_eq!(b.finish(), Err(Error::Short));
}
proptest! {
    #[test]
    fn radio_envelope_bounded(mask in any::<u32>(),payload in prop::collection::vec(any::<u8>(),0..180),bytes in prop::collection::vec(any::<u8>(),0..100)){
        let mut p=header(&[mask],&payload);
        p.extend_from_slice(&bytes);
        if let Ok((_,rest))=Status::parse(&p){prop_assert_eq!(rest,bytes.as_slice());}
        if let Ok(q)=Packet::parse(&p){
            let size=q.frame.header().len()+q.frame.payload().len()+4*usize::from(q.fcs.is_some());
            prop_assert!(size<=bytes.len()&&bytes.len()-size<4);
        }
    }
    #[test]
    fn aggregate_roundtrip(bodies in prop::collection::vec(prop::collection::vec(any::<u8>(),1..60),1..10)){
        let mut out=[0u8;800];
        let mut b=AggregateBuilder::new(&mut out);
        for body in &bodies{b.push(Msdu{destination:[2;6],source:[4;6],body}).unwrap();}
        let parts=Aggregate::new(b.finish().unwrap()).unwrap();
        let got:Vec<_>=parts.map(|m|m.body.to_vec()).collect();
        prop_assert_eq!(got,bodies);
    }
}

fn all_fields(encoding: Encoding) -> Status {
    use wlan::radiotap::{Ampdu, Rate};
    Status {
        tsf: Some(0xabcd_3141_5926_5358),
        flags: Flags::FCS | Flags::SHORT,
        rx_flags: 2,
        legacy: Some(18),
        frequency: Some(5180),
        channel_flags: 0x140,
        signal: Some(-68),
        noise: Some(-99),
        antenna: Some(3),
        ampdu: Some(Ampdu {
            reference: 0x5566_7788,
            flags: 0x24,
            crc: Some(9),
        }),
        rate: Some(Rate {
            encoding,
            mcs: Some(if encoding == Encoding::Ht { 15 } else { 7 }),
            streams: Some(2),
            width: Some(if encoding == Encoding::Ht {
                Width::Mhz40
            } else {
                Width::Mhz160
            }),
            guard_ns: Some(if encoding == Encoding::He { 3200 } else { 400 }),
        }),
    }
}

#[test]
fn aligned_header_has_checked_maximum_and_no_partial_write() {
    use wlan::radiotap::MAX_HEADER;
    for encoding in [Encoding::Ht, Encoding::Vht, Encoding::He] {
        let status = all_fields(encoding);
        let mut bytes = [255; MAX_HEADER + 1];
        let n = status.encode(&mut bytes).unwrap();
        assert_eq!(
            n,
            if encoding == Encoding::Ht {
                40
            } else {
                MAX_HEADER
            }
        );
        assert_eq!(bytes[25], 0);
        let (decoded, payload) = Status::parse(&bytes).unwrap();
        assert_eq!(decoded, status);
        assert_eq!(payload[0], 255);
        let mut small = [7; MAX_HEADER];
        assert_eq!(status.encode(&mut small[..n - 1]), Err(Error::Space));
        assert_eq!(small, [7; MAX_HEADER]);
    }
}

#[test]
fn impossible_rate_combinations_and_missing_channel() {
    let mut out = [0xaa; 64];
    let mut ht = all_fields(Encoding::Ht);
    ht.rate.as_mut().unwrap().streams = Some(1);
    assert_eq!(ht.encode(&mut out), Err(Error::Malformed));
    let mut vht = all_fields(Encoding::Vht);
    vht.rate.as_mut().unwrap().width = Some(Width::Mhz320);
    assert_eq!(vht.encode(&mut out), Err(Error::Unsupported));
    let mut he = all_fields(Encoding::He);
    he.rate.as_mut().unwrap().guard_ns = Some(400);
    assert_eq!(he.encode(&mut out), Err(Error::Unsupported));
    let mut no_channel = all_fields(Encoding::Ht);
    no_channel.frequency = None;
    assert_eq!(no_channel.encode(&mut out), Err(Error::Malformed));
    assert_eq!(out, [0xaa; 64]);
}

proptest! {
    #[test]
    fn optional_header_fields_round_trip(mask in any::<u16>(),tsf in any::<u64>(),flags in any::<u8>(),nss in 1u8..=8){
        let mut s=all_fields(Encoding::Vht);
        s.tsf=(mask&1!=0).then_some(tsf);
        s.flags=Flags(flags);
        if mask&2!=0{s.legacy=None;}
        if mask&4!=0{s.noise=None;}
        if mask&8!=0{s.signal=None;}
        if mask&16!=0{s.antenna=None;}
        if mask&32!=0{s.rx_flags=0;}
        if mask&64!=0{s.ampdu=None;}
        if mask&128!=0{s.frequency=None;s.channel_flags=0;}
        if mask&256!=0{s.rate=None;}else{s.rate.as_mut().unwrap().streams=Some(nss);}
        let mut bytes=[0;wlan::radiotap::MAX_HEADER];
        let n=s.encode(&mut bytes).unwrap();
        let (decoded,tail)=Status::parse(&bytes[..n]).unwrap();
        prop_assert_eq!(decoded,s);
        prop_assert!(tail.is_empty());
    }
}
