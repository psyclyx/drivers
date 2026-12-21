//! Physical mapping, packet filter fields and packed rows.
use csi2::{Bayer, DataType, Lanes, Link, PacketId, PackingError, Phy, Raw};
use proptest::prelude::*;

#[test]
fn lane_order_and_valid_ranges() {
    let m = Lanes::new(Phy::Dphy, &[3, 0, 1, 2]).unwrap();
    assert_eq!(m.count(), 4);
    assert_eq!(m.mask(), 15);
    assert_eq!(m.assignment(), 0x2103);
    assert_eq!(m.physical(1), Some(0));
    assert_eq!(m.physical(4), None);
    assert!(!m.is_identity());
    assert!(Lanes::new(Phy::Dphy, &[]).is_none());
    assert!(Lanes::new(Phy::Dphy, &[0, 1, 0]).is_none());
    assert!(Lanes::new(Phy::Cphy, &[3]).is_none());
    assert!(Lanes::new(Phy::Cphy, &[0, 1, 2, 3]).is_none());
    assert!(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap().is_identity());
}

#[test]
fn rate_limits_and_inward_timing_rounding() {
    let m = Lanes::new(Phy::Dphy, &[0, 1]).unwrap();
    assert!(Link::new(m, 0).is_none());
    assert!(Link::new(m, u64::MAX).is_none());
    let link = m.required(2_999_999_999).unwrap();
    assert_eq!(link.rate(), 1_500_000_000);
    let t = link.hs_settle().unwrap();
    assert_eq!((t.min_ps, t.max_ps), (89_000, 151_666));
    assert!(!t.contains(151_667));
    assert_eq!(t.cycles(200_000_000), Some(24));
    assert_eq!(t.cycles(1_000_000), None);
    let trios = Lanes::new(Phy::Cphy, &[1, 2]).unwrap();
    let c = trios.required(3_200_000_000).unwrap();
    assert_eq!(c.rate(), 700_000_000);
    assert_eq!(c.bits_per_second(), 3_200_000_000);
    assert_eq!(c.hs_settle(), None);
}

#[test]
fn short_and_extended_identifiers() {
    assert!(DataType::FE.short());
    assert!(!DataType::EMBEDDED8.short());
    assert_eq!(DataType::user(7).unwrap().bits(), 0x37);
    assert_eq!(DataType::user(8), None);
    assert_eq!(
        PacketId::decode(0xaa, 3),
        PacketId::new(14, Raw::Bits8.dt())
    );
    assert_eq!(PacketId::decode(0xab, 8), None);
    assert_eq!(PacketId::new(32, DataType::FS), None);
    assert_eq!(DataType::new(64), None);
    assert_eq!(Raw::Bits12.word_count(4000), Some(6000));
    assert_eq!(Raw::Bits10.word_count(3), None);
    assert_eq!(Raw::Bits16.word_count(40_000), None);
}

#[test]
fn packed_byte_order_matches_camera_rows() {
    let vectors: &[(Raw, &[u16], &[u8])] = &[
        (Raw::Bits8, &[0, 1, 2, 255], &[0, 1, 2, 255]),
        (
            Raw::Bits10,
            &[0x10, 0x21, 0x32, 0x43],
            &[4, 8, 12, 16, 0xe4],
        ),
        (Raw::Bits12, &[0xfff, 0x1c2], &[0xff, 0x1c, 0x2f]),
        (
            Raw::Bits14,
            &[0x3fff, 0x0041, 0x0082, 0x00c3],
            &[0xff, 1, 2, 3, 0x7f, 0x20, 0x0c],
        ),
        (Raw::Bits16, &[0x1234, 0xace0], &[0x34, 0x12, 0xe0, 0xac]),
    ];
    for &(raw, samples, wire) in vectors {
        let mut encoded = vec![0; wire.len()];
        let mut decoded = vec![0; samples.len()];
        raw.pack(samples, &mut encoded).unwrap();
        raw.unpack(wire, &mut decoded).unwrap();
        assert_eq!(encoded, wire);
        assert_eq!(decoded, samples);
    }
}

#[test]
fn failures_leave_destination_untouched() {
    let mut out = [0xcc; 5];
    assert_eq!(
        Raw::Bits10.pack(&[1, 2, 3, 1024], &mut out),
        Err(PackingError::Sample(1024))
    );
    assert_eq!(
        Raw::Bits10.pack(&[1, 2, 3], &mut out),
        Err(PackingError::Length)
    );
    assert_eq!(
        Raw::Bits20.pack(&[1, 2], &mut out),
        Err(PackingError::Unsupported)
    );
    assert_eq!(out, [0xcc; 5]);
    let mut dst = [19; 3];
    assert_eq!(
        Raw::Bits10.unpack(&out, &mut dst),
        Err(PackingError::Length)
    );
    assert_eq!(dst, [19; 3]);
}

#[test]
fn bayer_crop_accounts_for_both_axes() {
    assert_eq!(Bayer::Rggb.crop(1, 0), Bayer::Grbg);
    assert_eq!(Bayer::Rggb.crop(0, 5), Bayer::Gbrg);
    assert_eq!(Bayer::Bggr.crop(15, 29), Bayer::Rggb);
}

proptest! {
    #[test]
    fn encoded_rows_round_trip(precision in 0usize..5,mut data in prop::collection::vec(any::<u16>(),16)){
        let raw=[Raw::Bits8,Raw::Bits10,Raw::Bits12,Raw::Bits14,Raw::Bits16][precision];
        for s in &mut data{*s&=u16::MAX>>(16-raw.bits());}
        let mut image=vec![0;raw.row_bytes(16).unwrap()as usize];
        raw.pack(&data,&mut image).unwrap();
        let mut decoded=[0;16];
        raw.unpack(&image,&mut decoded).unwrap();
        prop_assert_eq!(&decoded[..],data.as_slice());
    }

    #[test]
    fn minimum_rate_meets_demand(bits in 1u64..=u64::MAX/2,cphy in any::<bool>(),n in 1usize..=3){
        let lanes=Lanes::new(if cphy{Phy::Cphy}else{Phy::Dphy},&[2,1,0][..n]).unwrap();
        let link=lanes.required(bits).unwrap();
        prop_assert!(link.bits_per_second()>=bits);
        if let Some(lower)=Link::new(lanes,link.rate()-1){prop_assert!(lower.bits_per_second()<bits);}
    }

    #[test]
    fn no_reserved_type_reinterpreted(di in any::<u8>(),high in 0u8..8){
        let packet=PacketId::decode(di,high).unwrap();
        prop_assert_eq!((packet.di(),packet.extension()),(di,high));
        if let Some(raw)=packet.dt().raw(){
            prop_assert_eq!(raw.dt(),packet.dt());
            let (n,b)=raw.group();
            prop_assert_eq!(n*raw.bits(),b*8);
        }
    }
}
