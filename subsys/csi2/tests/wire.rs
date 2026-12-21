//! Extended channels, lane stripes, recovery, lengths and raw packing.
use csi2::{
    DataType, Lanes, PacketId, PackingError, Phy, Raw,
    wire::{Error, Header, Packet, Repair},
};
use proptest::prelude::*;

fn cphy() -> Lanes {
    Lanes::new(Phy::Cphy, &[1, 2, 0]).unwrap()
}
fn dphy() -> Lanes {
    Lanes::new(Phy::Dphy, &[1, 2, 0, 3]).unwrap()
}
fn raw(vc: u8) -> PacketId {
    PacketId::new(vc, Raw::Bits10.dt()).unwrap()
}

#[test]
fn extended_header_and_every_error_position() {
    let id = PacketId::new(4, DataType::user(7).unwrap()).unwrap();
    let head = Header::new(id, 496);
    assert_eq!(head.dphy().unwrap(), [0x37, 0xf0, 1, 0x42]);
    let word = u32::from_le_bytes(head.dphy().unwrap());
    for bit in 0..32 {
        let bad = word ^ (1 << bit);
        assert_eq!(
            Header::read(dphy(), &bad.to_le_bytes()),
            Ok((head, Repair::Dphy { bit }))
        );
        for j in 0..bit {
            let double = (bad ^ (1 << j)).to_le_bytes();
            assert!(matches!(Header::read(dphy(), &double), Err(Error::Ecc(_))));
        }
    }
    let mut dst = [19; 24];
    assert_eq!(
        Packet::write(dphy(), raw(16), &[1], &mut dst),
        Err(Error::Channel(16))
    );
    assert_eq!(dst, [19; 24]);
}

#[test]
fn cphy_three_trios_and_odd_footer() {
    let lanes = cphy();
    let payload = [0x23, 0x56, 0x89, 0xbc, 0xe4];
    let h = Header::new(raw(31), 5);
    assert_eq!(h.cphy(), [7, 0xeb, 5, 0, 0xbf, 0x0a]);
    let mut dst = [0xcd; 50];
    let count = Packet::write(lanes, h.id, &payload, &mut dst).unwrap();
    assert_eq!(count, 48);
    let half = [
        7, 0xeb, 7, 0xeb, 7, 0xeb, 5, 0, 5, 0, 5, 0, 0xbf, 10, 0xbf, 10, 0xbf, 10,
    ];
    assert_eq!(dst[..18], half);
    assert_eq!(dst[18..36], half);
    assert_eq!(dst[36..41], payload);
    assert_eq!(dst[41..43], [0x4f, 0x71]);
    assert_eq!(dst[43..48], [0; 5]);
    let (packet, next) = Packet::read(lanes, &dst).unwrap();
    assert_eq!(packet.header, h);
    assert_eq!(packet.payload, payload);
    assert_eq!(packet.repair, Repair::None);
    assert_eq!(next, [0xcd; 2]);
    for n in 0..count {
        assert_eq!(Packet::read(lanes, &dst[..n]), Err(Error::Length));
    }
    dst[47] = 2;
    assert_eq!(Packet::read(lanes, &dst), Err(Error::Filler));
    dst[47] = 0;
    dst[38] ^= 1;
    assert!(matches!(Packet::read(lanes, &dst), Err(Error::Payload(_))));
    let (bad, _) = Packet::inspect(lanes, &dst).unwrap();
    let sum = bad.checksum.unwrap();
    assert_eq!(sum.received, 0x714f);
    assert!(!sum.valid());
}

#[test]
fn cphy_tolerates_five_missing_copies_and_rejects_conflicting_ones() {
    let lanes = cphy();
    let head = Header::new(PacketId::new(5, DataType::FS).unwrap(), 491);
    let mut first = [0; 36];
    let mut second = [0; 36];
    head.write(lanes, &mut first).unwrap();
    Header::new(head.id, 492).write(lanes, &mut second).unwrap();
    second[..18].copy_from_slice(&first[..18]);
    assert_eq!(Header::read(lanes, &second), Err(Error::Conflict));
    for (i, index) in [0, 8, 16, 19, 27, 35].into_iter().enumerate() {
        first[index] ^= 32;
        if i == 5 {
            assert_eq!(Header::read(lanes, &first), Err(Error::HeaderCrc));
        } else {
            assert_eq!(
                Header::read(lanes, &first),
                Ok((
                    head,
                    Repair::Cphy {
                        discarded: (2 << i) - 1
                    }
                ))
            );
        }
    }
}

#[test]
fn seal_in_place_and_preserve_short_destinations() {
    let id = raw(6);
    for lanes in [dphy(), cphy()] {
        let mut data = [0x76; 65];
        let start = lanes.header_bytes();
        let len = Header::new(id, 10).seal(lanes, &mut data).unwrap();
        assert_eq!(&data[start..start + 10], &[0x76; 10]);
        assert_eq!(Packet::read(lanes, &data).unwrap().0.payload, &[0x76; 10]);
        let mut small = [45; 65];
        assert_eq!(
            Packet::write(lanes, id, &[0; 10], &mut small[..len - 1]),
            Err(Error::Length)
        );
        assert_eq!(
            Header::new(id, 10).seal(lanes, &mut small[..len - 1]),
            Err(Error::Length)
        );
        assert_eq!(
            Packet::write(lanes, id.with_type(DataType::FE), &[0], &mut small),
            Err(Error::DataType)
        );
        assert_eq!(small, [45; 65]);
        let used = Packet::write(lanes, id, &[], &mut data).unwrap();
        assert_eq!(used, lanes.packet_bytes(Some(0)));
        let p = Packet::read(lanes, &data).unwrap().0;
        assert_eq!(p.checksum.unwrap().computed, 0xffff);
        assert_eq!(p.header.word_count(), Some(0));
    }
}
#[test]
fn maximum_word_count_rounds_up_without_wrapping() {
    let data = vec![15; 65536];
    for lanes in [dphy(), cphy()] {
        let mut buf = vec![0xa8; 65600];
        assert_eq!(
            Packet::write(lanes, raw(1), &data, &mut buf),
            Err(Error::Length)
        );
        assert!(buf.iter().all(|&v| v == 0xa8));
        let count = Packet::write(lanes, raw(1), &data[..65535], &mut buf).unwrap();
        assert_eq!(count, lanes.packet_bytes(Some(u16::MAX)));
        assert_eq!(Packet::read(lanes, &buf).unwrap().0.payload, &data[..65535]);
    }
}

#[test]
fn sub_byte_and_wide_formats() {
    let mut out = [0; 7];
    Raw::Bits6.pack_wire(&[1, 2, 3, 4], &mut out[..3]).unwrap();
    assert_eq!(out[..3], [0x81, 0x30, 0x10]);
    Raw::Bits7
        .pack_wire(&[1, 2, 3, 4, 5, 6, 7, 8], &mut out)
        .unwrap();
    assert_eq!(out, [1, 0xc1, 0x80, 0x50, 0x30, 0x1c, 0x10]);
    Raw::Bits16
        .pack_wire(&[0x1234, 0x5678], &mut out[..4])
        .unwrap();
    assert_eq!(out[..4], [0x12, 0x34, 0x56, 0x78]);
    Raw::Bits20
        .pack_wide(&[0xabcde, 0x12345], &mut out[..5])
        .unwrap();
    assert_eq!(out[..5], [0xab, 0x37, 0x12, 0xd1, 0x4b]);
    Raw::Bits24
        .pack_wide(&[0x00ab_cdef], &mut out[..3])
        .unwrap();
    assert_eq!(out[..3], [0xab, 0xde, 0xfc]);
    let save = out;
    assert_eq!(
        Raw::Bits24.pack_wide(&[0x0100_0000], &mut out[..3]),
        Err(PackingError::Wide(0x0100_0000))
    );
    assert_eq!(out, save);
    assert_eq!(Raw::Bits6.pixels(65535), Some(87380));
    assert_eq!(Raw::Bits10.pixels(19), None);
}

proptest! {
    #[test]
    fn packets_and_trailing_bytes(
        payload in prop::collection::vec(any::<u8>(),0..121),vc in 0..32u8,n in 0..4usize
    ){
        let lanes=if n==0{dphy()}else{Lanes::new(Phy::Cphy,&[2,0,1][..n]).unwrap()};
        let id=raw(if n==0{vc&15}else{vc});
        let mut buf=[0xa5;172];
        let used=Packet::write(lanes,id,&payload,&mut buf).unwrap();
        let (packet,rest)=Packet::read(lanes,&buf).unwrap();
        prop_assert_eq!(packet.header.id,id);
        prop_assert_eq!(packet.payload,payload.as_slice());
        prop_assert_eq!(rest,&buf[used..]);
        prop_assert!(rest.iter().all(|&v| v==0xa5));
        if n>0{prop_assert_eq!(used%(2*n),0);}
    }
    #[test]
    fn wide_groups_are_lossless(a in any::<u32>(),b in any::<u32>(),wide in any::<bool>()){
        let raw=if wide{Raw::Bits24}else{Raw::Bits20};
        let mask=(1<<raw.bits())-1;
        let input=[a&mask,b&mask];
        let mut result=[0;2];
        let mut packed=[0;6];
        let n=usize::from(raw.word_count(2).unwrap());
        raw.pack_wide(&input,&mut packed[..n]).unwrap();
        raw.unpack_wide(&packed[..n],&mut result).unwrap();
        prop_assert_eq!(result,input);
    }
    #[test]
    fn wire_groups_are_lossless(samples in any::<[u16;8]>(),n in 0..7usize){
        let raw=[Raw::Bits6,Raw::Bits7,Raw::Bits8,Raw::Bits10,Raw::Bits12,Raw::Bits14,Raw::Bits16][n];
        let mask=u16::MAX>>(16-raw.bits());
        let data=samples.map(|v|v&mask);
        let mut wire=[0;16];let mut dst=[0;8];
        let count=usize::from(raw.word_count(8).unwrap());
        raw.pack_wire(&data,&mut wire[..count]).unwrap();
        raw.unpack_wire(&wire[..count],&mut dst).unwrap();
        prop_assert_eq!(data,dst);
    }
}
