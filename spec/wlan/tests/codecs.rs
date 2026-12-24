//! Channel properties and bounded wire formats.
use proptest::prelude::*;
use wlan::{
    Band, Channel, Definition, Elements, Error, Id, Width,
    frame::{self, Aggregate, Data, Frame},
    ie,
    rsn::{self, MFPC, MFPR, Rsn, Suite, akm, cipher},
};

#[test]
fn number_space_and_exceptions() {
    for band in [Band::Ghz2, Band::Ghz5, Band::Ghz6] {
        for n in 0..=255 {
            if let Some(channel) = Channel::new(band, n) {
                assert_eq!(Channel::from_mhz(channel.mhz()), Some(channel));
            }
        }
    }
    assert_eq!(Channel::from_mhz(2484).unwrap().number(), 14);
    assert_eq!(Channel::from_mhz(4940).unwrap().number(), 188);
    assert_eq!(Channel::from_mhz(5935).unwrap().number(), 2);
    assert!(Channel::from_mhz(5975).unwrap().preferred());
    assert_eq!(Channel::from_mhz(5960), None);
    assert_eq!(Channel::from_mhz(2413), None);
}

fn ch(mhz: u16) -> Channel {
    Channel::from_mhz(mhz).unwrap()
}

#[test]
fn contiguous_split_and_punctured() {
    let c = Definition::new(ch(5975), ch(6105), None, Width::Mhz320, 0xc000).unwrap();
    assert_eq!(c.position(), 1);
    assert_eq!(c.channels().count(), 14);
    assert!(c.channels().any(|sub| sub == c.primary()));
    assert!(!Width::Mhz320.valid_mask(1, 3));
    assert!(!Width::Mhz80.valid_mask(0, 6));
    assert!(Definition::new(ch(5180), ch(5210), Some(ch(5290)), Width::Mhz80P80, 0).is_none());
    let split = Definition::new(ch(5220), ch(5210), Some(ch(5530)), Width::Mhz80P80, 0).unwrap();
    assert_eq!(split.channels().count(), 8);
    assert_eq!(split.channels().last(), Some(ch(5560)));
    assert!(Definition::new(ch(2422), ch(2432), None, Width::Mhz40, 0).is_some());
    assert!(Definition::new(ch(5935), ch(5965), None, Width::Mhz40, 0).is_none());
}

#[test]
fn extension_fragment_chain() {
    let body = [0x55; 512];
    let mut raw = [0; 530];
    let n = ie::write(Id::MULTI_LINK, &body, &mut raw).unwrap();
    assert_eq!(n, 519);
    assert_eq!(raw[..3], [255, 255, 107]);
    assert_eq!(raw[257..259], [242, 255]);
    let ie = Elements::new(&raw[..n]).next().unwrap().unwrap();
    assert_eq!(ie.id(), Id::MULTI_LINK);
    assert_eq!(ie.parts().count(), 3);
    assert!(ie.body().is_none());
    let mut out = [0; 512];
    assert_eq!(ie.copy(&mut out), Ok(512));
    assert_eq!(out, body);
    assert_eq!(Elements::new(&raw[..n - 1]).validate(), Err(Error::Short));
    assert_eq!(
        Elements::new(&[242, 1, 7]).validate(),
        Err(Error::Malformed)
    );
    assert_eq!(Elements::new(&[255, 0]).validate(), Err(Error::Malformed));
}

#[test]
fn rsn_suite_counts_and_optional_fields() {
    let mut bytes = [0; 26];
    let n = rsn::write(
        cipher::GCMP,
        cipher::CCMP,
        akm::SAE,
        MFPC | MFPR,
        Some(cipher::BIP_CMAC),
        &mut bytes,
    )
    .unwrap();
    assert_eq!(&bytes[2..6], &[0, 15, 172, 8]);
    let parsed = Rsn::parse(&bytes[..n]).unwrap();
    assert_eq!(parsed.management, Some(cipher::BIP_CMAC));
    assert_eq!(parsed.pairwise().next(), Some(cipher::CCMP));
    assert_eq!(parsed.akm().next(), Some(akm::SAE));
    assert_eq!(parsed.pmkids().len(), 0);
    assert!(Rsn::parse(&bytes[..18]).is_ok());
    bytes[18] = MFPR as u8;
    assert_eq!(Rsn::parse(&bytes), Err(Error::Malformed));
    bytes[6] = 255;
    assert_eq!(Rsn::parse(&bytes), Err(Error::Short));
}

#[test]
fn management_and_data_permutations() {
    let mut beacon = [0; 41];
    beacon[0] = 0x80;
    beacon[16..22].fill(3);
    beacon[32] = 100;
    beacon[36..].copy_from_slice(&[0, 3, 1, 2, 3]);
    // Anybody can send one that claims to have a fourth address.
    let mut odd = beacon;
    odd[1] = 3;
    assert_eq!(Frame::parse(&odd).unwrap().addresses(), None);
    let b = Frame::parse(&beacon).unwrap().beacon().unwrap();
    assert_eq!(b.ssid, Some(&[1, 2, 3][..]));
    assert_eq!(b.interval, 100);
    assert_eq!(b.bssid, [3; 6]);
    let mut mpdu = [0; 48];
    mpdu[0] = 0x88;
    mpdu[4..10].fill(1);
    mpdu[10..16].fill(2);
    mpdu[16..22].fill(3);
    mpdu[24..30].fill(4);
    for (ds, dst, src) in [(0, 1, 2), (1, 3, 2), (2, 1, 3), (3, 3, 4)] {
        mpdu[1] = ds;
        let f = Frame::parse(&mpdu).unwrap();
        assert_eq!(f.addresses(), Some(([dst; 6], [src; 6])));
    }
    mpdu[1] = 3 | 0x80;
    mpdu[30] = 5;
    mpdu[36..44].copy_from_slice(&frame::snap(0x800));
    mpdu[44..].copy_from_slice(b"test");
    let f = Frame::parse(&mpdu).unwrap();
    assert_eq!(f.qos(), Some(5));
    let Data::Single(msdu) = f.data().unwrap() else {
        panic!()
    };
    let mut out = [0; 18];
    assert_eq!(msdu.ethernet(&mut out), Ok(18));
    assert_eq!(&out[12..], b"\x08\0test");
    mpdu[1] |= 0x40;
    assert!(Frame::parse(&mpdu).unwrap().data().is_err());
}

#[test]
fn aggregate_requires_all_subframes() {
    let mut raw = [0u8; 33];
    raw[13] = 1;
    raw[14] = 7;
    raw[29] = 3;
    raw[30..].copy_from_slice(b"end");
    let mut iter = Aggregate::new(&raw).unwrap();
    assert_eq!(iter.next().unwrap().body, [7]);
    assert_eq!(iter.next().unwrap().body, b"end");
    assert!(iter.next().is_none());
    assert!(Aggregate::new(&raw[..32]).is_err());
    raw[..6].copy_from_slice(&[0xaa, 0xaa, 3, 0, 0, 0]);
    assert!(Aggregate::new(&raw).is_err());
}

proptest! {
    #[test]
    fn element_roundtrip(body in proptest::collection::vec(any::<u8>(),0..1024),selector in any::<u8>()){
        let mut raw=vec![0;body.len()+16];
        let id=Id::Extended(selector);
        let n=ie::write(id,&body,&mut raw).unwrap();
        let entry=Elements::new(&raw[..n]).first(id).unwrap().unwrap();
        prop_assert_eq!(entry.raw(),&raw[..n]);
        let mut out=vec![0;entry.len()];
        entry.copy(&mut out).unwrap();
        prop_assert_eq!(out,body);
    }
    #[test]
    fn arbitrary_headers_never_overread(data in proptest::collection::vec(any::<u8>(),0..100)){
        if let Ok(frame)=Frame::parse(&data){
            prop_assert_eq!(frame.header().len()+frame.payload().len(),data.len());
            if let Ok(beacon)=frame.beacon(){prop_assert!(Elements::new(beacon.ies).validate().is_ok());}
            if let Ok(Data::Single(msdu))=frame.data(){prop_assert!(msdu.body.len()<=data.len());}
        }
        if let Ok(parsed)=Rsn::parse(&data){
            prop_assert!(parsed.akm().len()>0 && parsed.pairwise().len()>0);
        }
    }
    #[test]
    fn unknown_suites_roundtrip(selector in any::<u32>()){
        let mut bytes=[0;20];
        rsn::write(Suite(selector),cipher::CCMP,akm::PSK,0,None,&mut bytes).unwrap();
        prop_assert_eq!(Rsn::parse(&bytes).unwrap().group,Suite(selector));
    }
}
