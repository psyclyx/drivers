//! Envelope, bitmap indexing, scan identity and channel geometry.
use ath10k::{
    htt::Format,
    wmi::{
        Advertisement, Event, Message, Ready, Services,
        channel::{Channel, Phy, Policy},
        init::chunk_bytes,
        scan::{Id, Scan},
        wake::{Pattern, native_offset},
    },
};
use hw::ByteSource;
use proptest::prelude::*;
use qca_fw::wmi::Tlvs;
use wlan::{Band, Definition, Width};
fn channel(n: u8) -> wlan::Channel {
    wlan::Channel::new(Band::Ghz5, n).unwrap()
}

#[test]
fn dual_segment_geometry() {
    let wide = |def| Channel {
        definition: def,
        policy: Policy::HT | Policy::VHT | Policy::DFS_SECOND,
        phy: Phy::Vht,
        minimum: 0,
        maximum: 34,
        regulatory: 36,
        antenna: 2,
    };
    for (primary, center) in [(36, 5210), (64, 5290)] {
        let d = Definition::new(channel(primary), channel(50), None, Width::Mhz160, 0).unwrap();
        let b = wide(d).words().unwrap();
        assert_eq!(&b[1..3], &[center, 5250]);
        assert_eq!(b[3] & 63, 15);
        assert_ne!(b[3] & Policy::PASSIVE.0, 0);
        assert_eq!(b[4].to_le_bytes(), [0, 34, 36, 0]);
    }
    let d = Definition::new(
        channel(36),
        channel(42),
        Some(channel(106)),
        Width::Mhz80P80,
        0,
    )
    .unwrap();
    let b = wide(d).words().unwrap();
    assert_eq!(&b[..3], &[5180, 5210, 5530]);
    assert_eq!(b[3] & 63, 14);
    assert_eq!(Phy::Ht.mode(d), None);
}

#[test]
fn privacy_and_padded_scan_arrays() {
    let mut out = [0xff; 400];
    let channels = [channel(36), channel(40)];
    let mut scan = Scan::passive(Id::linux(1), &channels);
    scan.ssids = &[b"abc", b""];
    scan.extra = &[1, 1, 6];
    scan.privacy = Some((
        eth::MacAddr([2, 0, 0, 0, 0, 0]),
        eth::MacAddr([3, 0, 0, 0, 0, 0]),
    ));
    let n = scan.encode(&mut out).unwrap();
    let msg = Message::parse(&out[..n]).unwrap();
    let a = Tlvs::new(msg.body)
        .collect::<core::result::Result<Vec<_>, _>>()
        .unwrap();
    assert_eq!(a.len(), 5);
    assert_eq!(a[0].value.u32_at(56), 0x1030);
    assert_eq!(a[1].value.u32_at(4), 5200);
    assert_eq!((a[2].tag, a[2].value.len()), (19, 72));
    assert_eq!(a[2].value[4..8], *b"abc\0");
    assert_eq!(a[3].value, [255, 255, 255, 255, 255, 255, 0, 0]);
    assert_eq!(a[4].value, [1, 1, 6, 0]);
    scan.extra = &[1, 4, 6];
    assert!(scan.encode(&mut out).is_err());
}

proptest! {
    #[test]
    fn parse_arbitrary_events(id in prop_oneof![Just(0x7001u32),Just(0x7007),Just(0x5003),Just(1),Just(2),Just(3),any::<u32>()],tag in prop_oneof![Just(44),Just(35),Just(559),Just(42),Just(552),any::<u16>()],bytes in proptest::collection::vec(any::<u8>(),0..512)){
        let mut msg=id.to_le_bytes().to_vec();
        msg.extend_from_slice(&qca_fw::wmi::tlv_header(tag,bytes.len() as u16));
        msg.extend_from_slice(&bytes);
        if let Ok(event)=Event::parse(&msg){
            match event{
                Event::Batch(b)=>prop_assert!(b.records().count()<=50),
                Event::Receive(p)=>prop_assert!(p.bytes.len()<=msg.len()),
                _=>{}
            }
        }
        let m=Message::parse(&msg).unwrap();
        let mut services=Services::default();
        if services.available(m).is_ok(){prop_assert_eq!(m.id,3);}
        if let Ok(a)=Advertisement::parse(m,services){prop_assert!(a.chunks().len()<=16);}
        if let Ok(r)=Ready::parse(m){prop_assert!(r.mac.is_valid());}
    }

    #[test]
    fn chunk_sizing(size in any::<u32>(),flags in 0u32..32,count in any::<u32>()){
        let n=match flags{0|8=>count,1|9=>5,2|4|10|12=>34,_=>0};
        let wanted=(u64::from(size).next_multiple_of(4))*u64::from(n);
        let bytes=chunk_bytes(size,flags,count);
        prop_assert_eq!(bytes,u32::try_from(wanted).ok().filter(|&n|n!=0));
    }

    #[test]
    fn filter_bitmap(offset in 0u8..150,len in 0usize..166,native in any::<bool>()){
        let bytes=vec![0x33;len];
        let mask=vec![0xff;len];
        let pattern=Pattern{vdev:0,slot:1,offset,bytes:&bytes,mask:&mask};
        let pos=|i:usize|{
            let e=usize::from(offset)+i;
            if native{native_offset(e as u16)as usize}else{e}
        };
        let format=if native{Format::Native}else{Format::Ethernet};
        let mut b=[0;400];
        let result=pattern.encode(&mut b,format);
        let valid=len>0&&pos(0)<=128&&pos(len-1)-pos(0)<148;
        prop_assert_eq!(result.is_ok(),valid);
        if let Ok(n)=result{
            let msg=Message::parse(&b[..n]).unwrap();
            let bitmap=Tlvs::find(msg.value(18,316).unwrap(),180).unwrap();
            prop_assert_eq!(bitmap.u32_at(296)as usize,pos(0));
            prop_assert_eq!(bitmap.u32_at(300)as usize,pos(len-1)+1-pos(0));
            for i in 0..len{
                let at=pos(i)-pos(0);
                prop_assert_eq!(bitmap[at],0x33);
                prop_assert_eq!(bitmap[at+148],255);
            }
            prop_assert_eq!(bitmap[148..296].iter().map(|&x|usize::from(x)).sum::<usize>(),255*len);
        }
    }
}
