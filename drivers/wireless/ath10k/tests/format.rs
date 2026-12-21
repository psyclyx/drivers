//! Board and copy-engine layouts.
use ath10k::{
    Depths, Engine, Error, Invalid,
    board::{Identity, MAGIC, NAME, Source},
    ce::{Descriptor, MAX_ADDRESS, valid_range},
    target::HOST,
};
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use qca_fw::board;

#[test]
fn snoc_name_ladder() {
    let mut b = [0; 512];
    let name = Identity {
        chip: 0xe3,
        board: 0x21,
        variant: b"lab",
    };
    let full = &b"bus=snoc,qmi-board-id=21,qmi-chip-id=e3,variant=lab"[..];
    let chip = &b"bus=snoc,qmi-board-id=21,qmi-chip-id=e3"[..];
    let board = &b"bus=snoc,qmi-board-id=21"[..];
    let mut dst = [0u8; NAME];
    for (kind, key) in [
        (Source::Variant, full),
        (Source::Chip, chip),
        (Source::Board, board),
    ] {
        let n = name.name(kind, &mut dst).unwrap();
        assert_eq!(&dst[..n], key);
    }
    let records = [
        (0, board, &b"d"[..]),
        (0, chip, &b"c"[..]),
        (0, full, &b"a"[..]),
    ];
    for (len, kind, data) in [
        (3, Source::Variant, b"a"),
        (2, Source::Chip, b"c"),
        (1, Source::Board, b"d"),
    ] {
        let n = board::build(&mut b, MAGIC, records[..len].iter().copied()).unwrap();
        assert_eq!(
            name.select(Some(&b[..n]), Some(b"z")),
            Ok((data.as_slice(), kind))
        );
    }
    assert_eq!(
        name.select(Some(b"?"), None),
        Err(Error::Invalid(Invalid::File))
    );
    assert_eq!(
        name.select(Some(b"?"), Some(b"z")),
        Ok((&b"z"[..], Source::Legacy))
    );
    assert_eq!(
        Identity {
            variant: b"x\0",
            ..name
        }
        .name(Source::Variant, &mut dst),
        Err(Error::Invalid(Invalid::Name))
    );
}
#[test]
fn gathered_descriptor_bytes() {
    let seg = Segment::new(BusAddr(0x3_1234_5678), 24);
    let d = Descriptor::source(seg, 0x123, true).unwrap();
    assert_eq!(
        d.encode(),
        [
            0x78, 0x56, 0x34, 0x12, 3, 0, 1, 0x80, 24, 0, 0x31, 0x12, 0, 0, 0, 0
        ]
    );
    assert!(Descriptor::source(Segment::new(BusAddr(MAX_ADDRESS), 2), 1, false).is_err());
    assert!(Descriptor::source(Segment::new(BusAddr(0), 0), 0, false).is_err());
    assert!(Descriptor::destination(BusAddr(u64::MAX)).is_err());
    assert_eq!(Descriptor::decode(&[0; 16], usize::MAX), None);
}
proptest! {
    #[test]
    fn descriptors(addr in 0..1u64<<35,bytes in 1u16..=u16::MAX,metadata in 0u16..4096,gather:bool,hash:u32){
        if let Ok(mut d)=Descriptor::source(Segment::new(BusAddr(addr),u32::from(bytes)),metadata,gather){
            d.hash=hash;
            let encoded=d.encode();
            prop_assert_eq!(Descriptor::decode(&encoded,0),Some(d));
            prop_assert_eq!(encoded[7]>>7,u8::from(gather));
        }else{
            prop_assert!(addr+u64::from(bytes)>1<<35);
        }
    }
    #[test]
    fn ranges(addr:u64,len:usize){
        let end=u128::from(addr)+len as u128;
        prop_assert_eq!(valid_range(BusAddr(addr),len),len>0 && end<=1<<35);
    }
    #[test]
    fn host_routes(id:u8,size:u16){
        let e=Engine::from_id(id);
        prop_assert_eq!(e.is_some(),matches!(id,0..=4|9..=11));
        if let Some(e)=e{
            prop_assert_eq!(Engine::ALL[e.index()],e);
            prop_assert_eq!(e as u8,id);
            prop_assert_eq!(e.source(),matches!(id,0|3|4));
            prop_assert_eq!(Depths([size;HOST]).bytes(e),(16+e.capacity())*usize::from(size));
        }
    }
    #[test]
    fn board_selector(chip:u32,board:u32,variant in "[a-zA-Z0-9_]{1,31}"){
        let mut b=[0;NAME];
        let id=Identity{chip,board,variant:variant.as_bytes()};
        let n=id.name(Source::Variant,&mut b).unwrap();
        let want=format!("bus=snoc,qmi-board-id={board:x},qmi-chip-id={chip:x},variant={variant}");
        prop_assert_eq!(&b[..n],want.as_bytes());
    }
}
