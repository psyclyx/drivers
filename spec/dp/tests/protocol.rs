//! Wire examples and arbitrary input.
use core::time::Duration;
use dp::{
    Drive, Error, Lanes, Link, Pattern, Rate, Sink, Status,
    alt::{Attention, Capability, Pin},
    aux::{Command, Reply, Request},
    dpcd,
};
use proptest::prelude::*;

const BLOCK: [u8; 15] = [0x14, 0x14, 0xc4, 0xc1, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0x82];
#[test]
fn receiver_and_negotiation() {
    let s = Sink::parse(&BLOCK).unwrap();
    assert!(s.tps3 && s.tps4 && s.fast_training && s.branch && s.extended);
    assert_eq!(s.ports, 1);
    assert_eq!(s.equalizer(), Pattern::Tps4);
    assert_eq!(s.equalizer().encode(), 7);
    assert_eq!(s.delay(true), Duration::from_micros(100));
    assert_eq!(s.delay(false), Duration::from_millis(8));
    let src = Link {
        enhanced: true,
        spread: true,
        fec: true,
        ..Link::new(Rate::Hbr3, Lanes::Two)
    };
    let l = s.negotiate(src, true);
    assert_eq!(l.config(), [0x14, 0x82]);
    assert_eq!(l.coding(), [16, 1]);
    assert_eq!(l.payload_kbps(), 8_432_640);
    assert!(l.fits(297_000, 24));
    assert!(!l.fits(594_000, 24));
    assert!(!s.negotiate(src, false).fec);
    let mut older = BLOCK;
    older[0] = 0x12;
    let s = Sink::parse(&older).unwrap();
    assert_eq!(s.equalizer(), Pattern::Tps3);
    assert_eq!(s.delay(true), Duration::from_millis(8));
    older[0] = 0x11;
    assert_eq!(Sink::parse(&older).unwrap().equalizer(), Pattern::Tps2);
}

#[test]
fn invalid_capabilities() {
    assert_eq!(Sink::parse(&BLOCK[..14]), Err(Error::Short));
    for (idx, val, e) in [
        (0, 0, Error::Revision(0)),
        (1, 255, Error::Rate(255)),
        (2, 3, Error::Lanes(3)),
    ] {
        let mut bad = BLOCK;
        bad[idx] = val;
        assert_eq!(Sink::parse(&bad), Err(e));
    }
}

#[test]
fn fallback_covers_combinations_once() {
    let mut l = Some(Link::new(Rate::Hbr3, Lanes::Four));
    let mut links = Vec::new();
    while let Some(v) = l {
        assert!(!links.contains(&v));
        links.push(v);
        l = v.lower(Rate::Hbr3);
    }
    assert_eq!(links.len(), 12);
    assert_eq!(links[4], Link::new(Rate::Hbr3, Lanes::Two));
    assert_eq!(links[11], Link::new(Rate::Rbr, Lanes::One));
}

#[test]
fn training_status_and_drive() {
    let s = Status::parse(&[0x77, 0x71, 0xc1, 0, 0x94, 0xf3]).unwrap();
    assert!(s.clock_recovered(Lanes::Four));
    assert!(s.equalized(Lanes::Two));
    assert!(!s.equalized(Lanes::Four));
    assert!(s.port_changed() && s.updated());
    assert_eq!(
        s.requests(Lanes::Four).map(Drive::encode),
        [8, 0x31, 0x27, 0x27]
    );
    assert_eq!(s.requests(Lanes::One).map(Drive::encode), [8, 0, 0, 0]);
    assert!(!Status([0x77, 0x77, 0, 0, 0, 0]).equalized(Lanes::Four));
    assert!(Drive::new(2, 2).is_none());
    assert_eq!(Status::parse(&[0; 4]), Err(Error::Short));
    assert_eq!(dpcd::sink_count(0xc1), 65);
}

#[test]
fn alt_mode_pin_selection_and_irq() {
    let receptacle = Capability(0x000c_1045);
    let plug = Capability(0x000c_1005);
    let prefer_usb = [Pin::D, Pin::C, Pin::E];
    assert_eq!(receptacle.select(&prefer_usb), Some(Pin::D));
    assert_eq!(plug.select(&prefer_usb), Some(Pin::E));
    assert_eq!(Capability(0x000c_1046).select(&prefer_usb), None);
    assert_eq!(Pin::D.configure_sink(), 0x806);
    assert_eq!(Pin::D.lanes(), Lanes::Two);
    assert_eq!(Pin::E.lanes(), Lanes::Four);
    assert_eq!(Pin::parse(12), None);
    let status = Attention(0x192);
    assert!(status.sink() && status.multifunction() && status.hpd() && status.irq());
    assert!(!status.usb() && !status.exit());
    assert!(!Attention(0x100).irq());
}

#[test]
fn aux_examples() {
    let req = Request::new(Command::NativeRead, 0x8_abcd, 16).unwrap();
    let mut raw = [0; 4];
    assert_eq!(req.write(&mut raw), Ok(4));
    assert_eq!(raw, [0x98, 0xab, 0xcd, 15]);
    assert_eq!(req.write(&mut raw[..3]), Err(Error::Short));
    let address = Request::parse(&[0x50, 0, 0x50]).unwrap();
    assert_eq!(address.command(), Command::ReadMot);
    assert!(address.command().read() && address.command().mot());
    assert_eq!(address.address(), 0x50);
    assert_eq!(address.count(), 0);
    assert_eq!(Reply::parse(Command::Write, 8), Ok(Reply::I2cDefer));
    assert_eq!(Reply::parse(Command::NativeRead, 8), Err(Error::Reply(8)));
    assert_eq!(
        Request::new(Command::NativeRead, 0, 0),
        Err(Error::Length(0))
    );
    assert_eq!(
        Request::new(Command::NativeWrite, 0xf_ffff, 2),
        Err(Error::Address(0xf_ffff))
    );
    assert_eq!(
        Request::new(Command::ReadMot, 0x400, 1),
        Err(Error::Address(0x400))
    );
}

proptest! {
    #[test]
    fn header_is_canonical(bytes in proptest::collection::vec(any::<u8>(),0..=6)){
        if let Ok(r)=Request::parse(&bytes){
            let mut encoded=[0;4];
            let len=r.write(&mut encoded).unwrap();
            prop_assert_eq!(&encoded[..len],bytes.as_slice());
            prop_assert!(r.count()<=16);
        }
    }
    #[test]
    fn status_masks_inactive_lanes(bytes in any::<[u8;6]>()){
        let status=Status(bytes);
        for lanes in [Lanes::One,Lanes::Two,Lanes::Four]{
            let d=status.requests(lanes);
            for (i,v) in d.iter().enumerate(){
                prop_assert!(v.swing()+v.pre()<=3);
                if i>=lanes.count(){prop_assert_eq!(*v,Drive::ZERO);}
            }
            if status.equalized(lanes){prop_assert!(status.clock_recovered(lanes));}
        }
    }
    #[test]
    fn reserve_fec_payload(pixel in any::<u32>(), bpp in any::<u8>()){
        let base=Link::new(Rate::Hbr3,Lanes::Four);
        let fec=Link{fec:true,..base};
        let needed=u64::from(pixel)*u64::from(bpp);
        prop_assert_eq!(fec.fits(pixel,bpp),needed>0&&needed<=25_297_920);
        if fec.fits(pixel,bpp){prop_assert!(base.fits(pixel,bpp));}
    }
}

#[test]
fn source_sink_plug_and_cable_fields() {
    for (v, src, dst, cable) in [
        (0x000c_1047, 16, 12, 12),
        (0x000c_1007, 12, 16, 12),
        (0x000c_1046, 16, 0, 12),
        (0x000c_1045, 0, 12, 12),
        (0x000c_104b, 0, 0, 0),
        (0x003f_3f47, 60, 60, 60),
    ] {
        let cap = Capability(v);
        assert_eq!(
            (cap.source_pins(), cap.sink_pins(), cap.cable_pins()),
            (src, dst, cable)
        );
    }
    let status = Attention(12);
    assert!(status.low_power() && status.enabled());
    assert!(!status.hpd());
}
