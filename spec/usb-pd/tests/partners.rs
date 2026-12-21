//! Partner capabilities, cable discovery and status.
use proptest::prelude::*;
use usb_pd::{
    Error, Frame, Header, Message, Revision, Roles, Sop,
    caps::{self, Caps, Rdo},
    data,
    power::{Draw, Request},
    status::{self, Alert, Pps, Source, Status},
    vdm::{self, Identity, Kind, Vdm, Version},
};

fn h(kind: u8) -> Header {
    Header {
        kind,
        id: 5,
        roles: Roles {
            source: true,
            host: true,
            revision: Revision::R3,
        },
    }
}
fn vdm(command: u8) -> Vdm {
    Vdm {
        svid: vdm::USB_PD,
        version: Version::V2,
        position: 0,
        kind: Kind::Ack,
        command,
    }
}
fn msg(word: u32) -> Message {
    Message::data(
        Header {
            roles: Roles {
                source: false,
                host: false,
                revision: Revision::R3,
            },
            ..h(data::REQUEST)
        },
        &[word],
    )
    .unwrap()
}
const FIRST: u32 = 0x2681_912c;
const OTHER: u32 = 0x0002_d0c8;
const PPS: u32 = 0xc0dc_213c;
#[test]
fn local_caps() {
    let c = Caps::new(&[FIRST, OTHER, PPS]).unwrap();
    assert_eq!(c.words(Revision::R2), [FIRST, OTHER]);
    assert_eq!(c.words(Revision::R3), [FIRST, OTHER, PPS]);
    assert_eq!(
        caps::first(&c.message(h(data::SINK_CAP)).unwrap()).unwrap(),
        c.fixed()
    );
    assert!(c.fixed().dual_power() && c.fixed().dual_data() && c.fixed().usb());
    assert_eq!(c.fixed().fast_swap(900), Some(900));
    for bad in [
        &[FIRST, FIRST][..],
        &[FIRST, PPS, OTHER],
        &[FIRST, PPS, PPS],
        &[OTHER],
        &[FIRST; 8],
        &[],
    ] {
        assert!(Caps::new(bad).is_err());
    }
    let partner = Message::data(h(data::SOURCE_CAP), &[FIRST, 0xd15c_1032, PPS]).unwrap();
    assert_eq!(caps::first(&partner), Ok(c.fixed()));
    assert!(partner.offer(2).is_err());
    assert!(partner.offer(3).is_ok());
}
#[test]
fn mismatch_and_flags() {
    let c = Caps::new(&[FIRST, OTHER, PPS])
        .unwrap()
        .message(h(data::SOURCE_CAP))
        .unwrap();
    let req = Request {
        position: 2,
        draw: Draw::Current(2000, 3000),
        usb: true,
        no_suspend: false,
        mismatch: true,
    };
    let word = req.encode(c.offer(2).unwrap()).unwrap();
    assert!(Rdo::parse(&msg(word & !(1 << 26)), &c).is_err());
    assert!(Rdo::parse(&msg(word + (1 << 10)), &c).is_err());
    assert_eq!(
        Rdo::parse(&msg(word | 0xc0_0000), &c),
        Ok(Rdo {
            request: req,
            unchunked: true,
            epr: true
        })
    );
    assert!(Rdo::parse(&msg(word | (1 << 27)), &c).is_err());
}
#[test]
fn telemetry() {
    let mk = |kind, d: &[u8]| Message::extended(h(kind), d, 0).unwrap();
    let m = mk(status::PPS_STATUS, &[0xc2, 1, 60, 12]);
    let p = Pps::parse(&m).unwrap();
    assert_eq!(
        (p.mv(), p.ma(), p.thermal(), p.limited()),
        (Some(9000), Some(3000), 2, true)
    );
    assert_eq!(Pps(!0).mv(), None);
    assert_eq!(Pps(!0).ma(), None);
    assert_eq!(
        Pps::parse(&mk(status::PPS_STATUS, &[0; 3])),
        Err(Error::Length)
    );
    assert!(Status::parse(&m).is_err());
    let m = mk(status::STATUS, &[44, 3, 0, 2, 0, 5]);
    let status = Status::parse(&m).unwrap();
    assert!(status.fault());
    assert_eq!(status.power, Some(5));
    assert_eq!(status.state, None);
    let mut d = [0; 25];
    d[..4].copy_from_slice(&[0x21, 0x43, 0x65, 0x87]);
    d[23] = 45;
    d[24] = 88;
    for len in 24..=25 {
        let s = Source::parse(&mk(status::SOURCE_CAP_EXT, &d[..len])).unwrap();
        assert_eq!(
            s,
            Source {
                vendor: 0x4321,
                product: 0x8765,
                xid: 0,
                watts: 45
            }
        );
    }
    let a = Alert::parse(&Message::data(h(data::ALERT), &[0x6a75_0000]).unwrap()).unwrap();
    assert!(a.fault() && a.changed() && a.battery());
    assert_eq!((a.fixed(), a.removable()), (7, 5));
}
#[test]
fn identity() {
    let id = (3 << 27) | (1 << 26) | 0x17;
    let v = vdm(vdm::IDENTITY);
    let mut f = Frame {
        target: Sop::Prime,
        message: v.message(h(data::VDM), &[id, 2, 3, 2 << 5]).unwrap(),
    };
    let d = Identity::parse(&f).unwrap();
    assert_eq!(d.product, Some(3));
    assert!(d.modal());
    assert_eq!(d.cable_ma(), Some(5000));
    let mut old = h(data::VDM);
    old.roles.revision = Revision::R2;
    assert!(v.message(old, &[id, 2, 3, 4]).is_err());
    f.message = Vdm {
        version: Version::V1,
        ..v
    }
    .message(old, &[id, 4, 1 << 5])
    .unwrap();
    let d = Identity::parse(&f).unwrap();
    assert_eq!(d.product, None);
    assert_eq!(d.cable_ma(), Some(3000));
}
#[test]
fn discovery_and_enter() {
    let r = vdm(vdm::SVIDS)
        .message(h(data::VDM), &[0xff01_b0b0, 0x0102_0000, 4])
        .unwrap();
    assert_eq!(
        vdm::svids(&r).unwrap().collect::<Vec<_>>(),
        [0xff01, 0xb0b0, 0x0102]
    );
    assert_eq!(r.object(0), Some(0xff00_a042));
    let q = Vdm {
        svid: 0xff01,
        kind: Kind::Init,
        position: 1,
        ..vdm(vdm::ENTER)
    };
    assert_eq!(q.encode(), Ok(0xff01_a104));
    assert_eq!(q.message(h(data::VDM), &[1]), Err(Error::Length));
    let ack = Vdm {
        kind: Kind::Ack,
        version: Version::V1,
        ..q
    };
    assert!(ack.answers(q));
    assert!(!ack.answers(Vdm { position: 2, ..q }));
    assert!(
        Vdm {
            command: vdm::ATTENTION,
            ..ack
        }
        .encode()
        .is_err()
    );
    assert!(Vdm { position: 0, ..q }.encode().is_err());
    assert!(Vdm::decode(0xff01_a124).is_err());
}
proptest! {
    #[test]
    fn raw_vdo(raw:u32){
      if let Ok(v)=Vdm::decode(raw){
         prop_assert_eq!(v.encode(),Ok(raw));
         prop_assert_eq!(v.svid,u16::try_from(raw>>16).unwrap());
         prop_assert_eq!(u32::from(v.position),(raw>>8)&7);
      }
    }
}
