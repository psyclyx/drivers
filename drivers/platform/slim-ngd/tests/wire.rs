//! Byte fixtures for both channel protocols and arbitrary malformed frames.
mod common;
use common::*;
use proptest::prelude::*;
use slim_ngd::{Dialect, Error, Fault, Frame, Invalid, wire};
use slimbus::{Access, Action, Command, Flow, Format, Port, Schedule, Space};

#[test]
fn wire_messages() {
    let report = Frame::report().unwrap();
    assert_eq!(report.raw(), [0xc7, 1, 0xff, 0xd9, 0xc5, 1, 1]);
    assert_eq!(report.padded(), [0xc7, 1, 0xff, 0xd9, 0xc5, 1, 1, 0]);
    assert_eq!(
        Frame::query(EA, 7).unwrap().raw(),
        [0x4a, 0x0d, 0xff, 7, 6, 4, 0x10, 0x32, 0x77, 0x11]
    );
    let mut data = [0; 4];
    let a = Access::exchange(Space::Information, 0x8aa, &[0x42; 4], &mut data).unwrap();
    assert_eq!(
        Frame::element(la(), &a, 9).unwrap().raw(),
        [10, 0x21, 0x15, 9, 0xab, 0x8a, 0x42, 0x42, 0x42, 0x42]
    );
    let v = Access::write(Space::Value, 0x44, &[3]).unwrap();
    assert_eq!(
        Frame::element(la(), &v, 22).unwrap().raw(),
        [6, 0x68, 0x15, 0x48, 4, 3]
    );
    assert_eq!(
        Frame::repeat(la(), 0x44, &[3]).unwrap().raw(),
        [0x46, 0, 0x15, 0x48, 4, 3]
    );
}
#[test]
fn management_protocol() {
    let framer = fast().framer;
    let schedule = Schedule::new(framer, Flow::Sink, Format::pcm(44_100, 16)).unwrap();
    let define = Command::Define {
        owner: la(),
        channels: &[0xa8, 0xa9],
        schedule,
        activate: true,
    };
    let sps = Frame::control(Dialect::Sps, framer, define, 0xfe).unwrap();
    assert_eq!(
        sps.raw(),
        [0x4a, 0x21, 0xff, 0x35, 0x24, 0x22, 0x8b, 0xfe, 0xa8, 0xa9]
    );
    let linux = Frame::control(Dialect::Linux, framer, define, 0xfe).unwrap();
    assert_eq!(
        linux.raw(),
        [0x4a, 0x21, 0xff, 0x15, 0x24, 0x21, 0x0b, 0xfe, 0xa8, 0xa9]
    );
    let port = Port {
        device: la(),
        number: 7,
        flow: Flow::Source,
    };
    for (c, code, data) in [
        (
            Command::Connect {
                port,
                channel: 0x90,
            },
            0x2c,
            &[0x15, 7, 0x90, 4][..],
        ),
        (Command::Disconnect { port }, 0x2e, &[0x15, 7, 4]),
        (
            Command::Manage {
                owner: la(),
                channels: &[33, 34],
                action: Action::Remove,
            },
            0x23,
            &[0x95, 4, 33, 34],
        ),
        (
            Command::Reserve {
                owner: la(),
                slots: 19,
            },
            0x28,
            &[0x75, 2, 4],
        ),
        (Command::Reconfigure { owner: la() }, 0x24, &[4, 0x15]),
    ] {
        let f = Frame::control(Dialect::Sps, framer, c, 4).unwrap();
        assert_eq!(f.code(), code);
        assert_eq!(f.payload(), data);
        assert_eq!(f.destination(), Some(0xff));
    }
}
#[test]
fn rejects_invalid_lengths_and_codes() {
    for bytes in [&[][..], &[2], &[2, 0], &[0x63, 1], &[0x1f, 0x80, 0]] {
        assert_eq!(Frame::parse(bytes), Err(Error::Device(Fault::Frame)));
    }
    for (kind, code, logical, bytes) in [
        (0, 0, Some(9), 29),
        (2, 3, None, 30),
        (8, 0, Some(4), 0),
        (6, 128, None, 0),
    ] {
        assert_eq!(
            Frame::new(kind, code, logical, &[0; 40][..bytes]),
            Err(Invalid::Message.into())
        );
    }
}
proptest! {
    #[test]
    fn arbitrary_wire_and_padding(raw in any::<[u8;40]>(),n in 0usize..=40){
        let parsed=Frame::parse(&raw[..n]);
        let len=usize::from(raw[0]&31);
        prop_assert_eq!(parsed.is_ok(),len<=n&&len>=2+usize::from(raw[1]&0x80==0));
        if let Ok(f)=parsed{
            prop_assert_eq!(f.raw(),&raw[..len]);
            prop_assert_eq!(f.padded().len(),len.next_multiple_of(4));
            prop_assert!(f.padded()[len..].iter().all(|&v|v==0));
            prop_assert_eq!(Frame::new(f.kind(),f.code(),f.destination(),f.payload()),Ok(f));
        }
    }
    #[test]
    fn logical_boundaries(kind in 0u8..=9,code in any::<u8>(),address in prop::option::of(any::<u8>()),n in 0usize..=32){
        let f=Frame::new(kind,code,address,&[0x44;wire::PADDED][..n]);
        prop_assert_eq!(f.is_ok(),kind<8&&code<128&&n+2+usize::from(address.is_some())<=31);
        if let Ok(f)=f{prop_assert_eq!(Frame::parse(f.padded()),Ok(f));}
    }
}
