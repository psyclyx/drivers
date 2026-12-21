//! Network settings and integration with production RMNET.
mod common;
use common::{MAP, ignore, online, world};
use proptest::prelude::*;
use qcom_wds::{Binding, Family, Network};
use qmap::Mode;
use qmi::wds::runtime::{Ipv6, Settings};
use rmnet::{Bearer, Config, Controller, Direction, Flow, Format, Interface, Route, Tables};

#[test]
fn reject_mismatched_or_unusable_parameters() {
    let mut settings = Settings {
        family: Some(4),
        mtu: Some(1500),
        ..Default::default()
    };
    assert!(Network::read(Family::V6, &settings).is_err());
    for mtu in [0, 67, 65_536, u32::MAX] {
        settings.mtu = Some(mtu);
        assert!(Network::read(Family::V4, &settings).is_err());
    }
    settings.family = Some(6);
    settings.mtu = Some(1279);
    assert!(Network::read(Family::V6, &settings).is_err());
    settings.mtu = Some(1280);
    settings.address6 = Some(Ipv6 {
        address: [0; 16],
        prefix: 129,
    });
    assert!(Network::read(Family::V6, &settings).is_err());
}
#[test]
fn packet_handle_supplies_rmnet_link_parameters() {
    let s = world();
    let (mut c, mut peer) = online(&s);
    let Binding::Mux(link, _) = peer.service.binding else {
        panic!()
    };
    assert_eq!(link, MAP);
    let Some(Network::V4(v4, Some(mtu))) = c.device().network() else {
        panic!()
    };
    let mut interfaces = [Interface::default()];
    let mut flows = [Flow::default()];
    let mut bearers = [Bearer::default()];
    let tables = Tables {
        interfaces: &mut interfaces,
        flows: &mut flows,
        bearers: &mut bearers,
    };
    let mut path = Controller::new(tables, Config::LINUX).unwrap();
    let dir = Direction {
        mode: Mode::V5,
        bytes: 4096,
        datagrams: 4,
    };
    path.start(
        &s,
        Format {
            up: dir,
            down: dir,
            alignment: 4,
        },
    )
    .unwrap();
    path.bind(link.mux, mtu, peer.service.subscription.map(|v| v as u8))
        .unwrap();
    let mut datagram = [0; 32];
    datagram[0] = 0x45;
    datagram[8] = 64;
    datagram[9] = 17;
    datagram[12..16].copy_from_slice(&v4.address.unwrap().to_be_bytes());
    datagram[16..20].copy_from_slice(&[192, 0, 2, 7]);
    datagram[20..24].copy_from_slice(&[0, 9, 0, 10]);
    raw_ip::repair(&mut datagram, raw_ip::Checksum::Full).unwrap();
    let mut b = [0; 2048];
    let mut batch = path.batch(&mut b).unwrap();
    batch
        .push(s.now(), Route::new(link.mux), datagram.as_slice())
        .unwrap();
    let frame = Mode::V5.frames(batch.wire()).next().unwrap().unwrap();
    assert_eq!(frame.header().mux, link.mux);
    assert_eq!(raw_ip::verify(&frame.payload()), Ok(raw_ip::Status::Valid));
    batch.commit(s.now()).unwrap();
    path.unbind(link.mux).unwrap();
    s.run(c.deactivate(&mut peer, &s, None, &mut ignore))
        .unwrap();
    path.stop(&s).unwrap();
}
proptest! {
    #[test]
    fn ipv4_contiguity(mask in any::<u32>()){
        let s=Settings{netmask:Some(mask),..Default::default()};
        let valid=(!mask)&(!mask).wrapping_add(1)==0;
        prop_assert_eq!(Network::read(Family::V4,&s).is_ok(),valid);
    }
    #[test]
    fn all_prefixes(n in 0..=32u32){
        let mask=u32::MAX.checked_shl(32-n).unwrap_or(0);
        let s=Settings{netmask:Some(mask),..Default::default()};
        let Network::V4(v,mtu)=Network::read(Family::V4,&s).unwrap()else{panic!()};
        prop_assert_eq!(v.prefix,Some(n as u8));
        prop_assert_eq!(mtu,None);
    }
    #[test]
    fn ipv6_prefix_limits(n in any::<u8>()){
        let s=Settings{gateway6:Some(Ipv6{address:[0;16],prefix:n}),..Default::default()};
        prop_assert_eq!(Network::read(Family::V6,&s).is_ok(),n<=128);
    }
}
