//! H:4 stream boundaries, RAM patch records and transactional NVM edits.
mod common;
use bt_hci::PacketType;
use common::*;
use hci_uart::{
    Error, Fault, Invalid, Unsupported,
    wire::{
        Decoder, Frame, Protocol, Signal,
        bcm::{Hcd, Pcm, SleepMode, speed},
        qca::{Baud, Mode, Nvm, Patch, Version},
        valid_tx,
    },
};
use proptest::prelude::*;

#[test]
fn mixed_packets_and_vendor_indicators() {
    let mut storage = [0; 80];
    let mut rx = Decoder::new(&mut storage, Protocol::Qca).unwrap();
    assert_eq!(
        rx.feed(&[0xfd, 0xfe]),
        (1, Ok(Some(Frame::Ibs(Signal::Wake))))
    );
    assert_eq!(rx.feed(&[4, 0xff]), (2, Ok(None)));
    let (used, packet) = rx.feed(&[2, 0xfd, 0xfe, 0xfc]);
    assert_eq!(used, 3);
    let p = rx.packet(packet.unwrap().unwrap()).unwrap();
    assert_eq!(p.kind, PacketType::Event);
    assert_eq!(p.bytes, [0xff, 2, 0xfd, 0xfe]);
    assert_eq!(rx.feed(&[0xfc]), (1, Ok(Some(Frame::Ibs(Signal::Ack)))));
    assert_eq!(
        rx.feed(&[5, 1, 0, 0, 0xc0]),
        (5, Ok(Some(Frame::Hci(PacketType::Iso, 4))))
    );
    assert_eq!(rx.feed(&[7]), (1, Err(Error::Device(Fault::Indicator(7)))));
    rx.reset(Protocol::Broadcom);
    assert_eq!(rx.feed(&[0, 0x31]), (1, Ok(Some(Frame::Diagnostic(0, 0)))));
    assert_eq!(rx.feed(&[0x31]), (1, Ok(Some(Frame::Diagnostic(0x31, 0)))));
    assert_eq!(rx.feed(&[0x34]), (1, Ok(Some(Frame::Diagnostic(0x34, 0)))));
    assert_eq!(rx.feed(&[7]), (1, Ok(None)));
    let (used, r) = rx.feed(&[4; 64]);
    assert_eq!(used, 63);
    assert_eq!(rx.diagnostic(r.unwrap().unwrap()).unwrap(), [4; 63]);
}
#[test]
fn oversize_recovers_at_declared_boundary() {
    let mut storage = [0; 6];
    let mut rx = Decoder::new(&mut storage, Protocol::Qca).unwrap();
    assert_eq!(
        rx.feed(&[2, 1, 0, 9, 0]),
        (5, Err(Error::Device(Fault::Length(13))))
    );
    assert_eq!(rx.feed(&[0xfd; 8]), (8, Ok(None)));
    assert_eq!(rx.needed(), 1);
    assert_eq!(
        rx.feed(&[0xfd, 4, 0xe, 0]),
        (4, Ok(Some(Frame::Hci(PacketType::Event, 2))))
    );
    assert!(rx.idle());
    rx.reset(Protocol::H4);
    assert!(rx.feed(&[0xfd]).1.is_err());
    assert!(rx.feed(&[1]).1.is_err());
    assert!(!valid_tx(PacketType::Event, &[1, 0]));
    assert!(Decoder::new(&mut [0; 3], Protocol::H4).is_err());
}
#[test]
fn hcd_preflight_and_parameters() {
    let commands = hcd().commands().collect::<Vec<_>>();
    assert_eq!(commands.len(), 2);
    assert_eq!(commands[0].0.0, 0xfc4c);
    assert_eq!(commands[1].1, [255; 4]);
    for b in [
        &[][..],
        &[0],
        &[0x2e, 0xfc],
        &[0, 0, 0],
        &[0x4c, 0xfc, 6, 0, 0, 0, 0, 5],
        &[0x2e, 0xfc, 0, 1],
    ] {
        assert!(matches!(
            Hcd::parse(b),
            Err(Error::Invalid(Invalid::Firmware))
        ));
    }
    assert_eq!(speed(3_000_000), [0, 0, 0xc0, 0xc6, 0x2d, 0]);
    assert_eq!(
        SleepMode::linux(true, false).bytes(),
        [1, 2, 2, 1, 0, 1, 1, 0, 0, 0, 0, 1]
    );
    assert_eq!(Pcm::from_bytes([1, 2, 3, 4, 5]).bytes(), [1, 2, 3, 4, 5]);
}
#[test]
fn patch_and_version() {
    let version = Version::parse(&[0, 2, 0x34, 0x12, 0, 0, 0, 0, 1, 2, 0, 0, 0, 9]).unwrap();
    assert_eq!(version.suffix(), 0x21);
    let file = patch(486, 3);
    let p = Patch::parse(&file).unwrap();
    assert_eq!(p.mode(), Mode::Stream);
    assert!(!p.mode().vendor(false));
    assert!(p.mode().vendor(true));
    assert!(p.matches(version));
    assert!(!p.matches(Version {
        product: 99,
        ..version
    }));
    assert_eq!(p.revision(), 7);
    assert!(Patch::parse(&file[..485]).is_err());
    assert!(matches!(
        Patch::parse(&patch(64, 6)),
        Err(Error::Unsupported(Unsupported::Mode(6)))
    ));
    assert!(Version::parse(&[0; 14]).is_err());
    assert!(Version::parse(&[0, 2, 1, 0, 0, 0, 0, 0, 1, 2, 0, 0, 0, 0]).is_err());
    assert_eq!(Baud::new(4_000_000).unwrap().code(), 15);
    assert!(Baud::new(4_010_000).is_none());
}
#[test]
fn combined_fm_section_is_immutable() {
    let bt = nvm();
    let fm = tlv(3, &[3; 23]);
    let mut body = bt.clone();
    body.extend(&fm);
    let mut outer = tlv(4, &body);
    let file = Nvm::prepare(&mut outer, Baud::new(HIGH).unwrap(), true).unwrap();
    assert_eq!(file.factory().unwrap().0, [0x22; 6]);
    assert_eq!(&file.bytes()[8 + 18 + 12..8 + 18 + 16], &[0x82, 4, 14, 17]);
    assert_eq!(file.bytes()[8 + 18 + 16 + 12], 0x31);
    assert_eq!(&file.bytes()[4 + bt.len()..], fm);
    let disabled = Nvm::prepare(&mut outer, Baud::BOOT, false).unwrap();
    assert_eq!(&disabled.bytes()[4..4 + bt.len()], bt);
}
#[test]
fn no_early_mutation_of_invalid_nvm() {
    for bad in [tag(2, &[2; 5]), tag(27, &[]), tag(17, &[1; 4]), vec![9; 7]] {
        let mut contents = tag(17, &[1, 2, 3]);
        contents.extend(bad);
        let mut bytes = tlv(2, &contents);
        let original = bytes.clone();
        assert!(Nvm::prepare(&mut bytes, Baud::BOOT, true).is_err());
        assert_eq!(bytes, original);
    }
}
proptest! {
    #[test]
    fn packet_fragmentation(kind in 2..=5u8,mut data in prop::collection::vec(any::<u8>(),0..=250),chunk in 1..20usize){
        let packet=PacketType::from_u8(kind).unwrap();
        let n=data.len() as u8;
        let mut src=match packet{
            PacketType::Event=>vec![4,0xff,n],
            PacketType::Sco=>vec![3,1,0,n],
            _=>vec![kind,1,0,n,0],
        };
        src.append(&mut data);
        let mut staging=[0;264];
        let mut rx=Decoder::new(&mut staging,Protocol::Qca).unwrap();
        let mut completed=None;
        for part in src.chunks(chunk){
            let (used,result)=rx.feed(part);
            prop_assert_eq!(used,part.len());
            prop_assert!(completed.is_none());
            completed=result.unwrap();
        }
        prop_assert!(rx.idle());
        let got=rx.packet(completed.unwrap()).unwrap();
        prop_assert_eq!(got.kind,packet);
        prop_assert_eq!(got.bytes,&src[1..]);
    }
    #[test]
    fn arbitrary_bytes_make_progress(input in prop::collection::vec(any::<u8>(),0..=315),capacity in 4..=68usize){
        let mut buf=vec![0;capacity];
        let mut rx=Decoder::new(&mut buf,Protocol::Broadcom).unwrap();
        let mut rest=input.as_slice();
        while !rest.is_empty(){
            let (n,frame)=rx.feed(rest);
            prop_assert!(n>0&&n<=rest.len());
            prop_assert!((1..=capacity).contains(&rx.needed()));
            if let Ok(Some(Frame::Hci(_,length)))=frame{prop_assert!(length<=capacity);}
            rest=&rest[n..];
        }
    }
    #[test]
    fn arbitrary_firmware_is_total(mut bytes in prop::collection::vec(any::<u8>(),0..=300)){
        if let Ok(image)=Hcd::parse(&bytes){
            prop_assert_eq!(image.commands().map(|(_,p)|p.len()+3).sum::<usize>(),bytes.len());
        }
        if let Ok(p)=Patch::parse(&bytes){prop_assert!(p.bytes().len()>=29);}
        let original=bytes.clone();
        if Nvm::prepare(&mut bytes,Baud::BOOT,true).is_err(){prop_assert_eq!(bytes,original);}
    }
    #[test]
    fn speed_roundtrip(code in any::<u8>()){
        if let Some(baud)=Baud::parse(code){
            prop_assert_eq!(baud.code(),code);
            prop_assert_eq!(Baud::new(baud.rate()),Some(baud));
        }else{prop_assert!(code>17);}
    }
}
