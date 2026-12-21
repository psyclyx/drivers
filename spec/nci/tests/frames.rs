//! Header, limits and fragmented credit tests.
use nci::{Assembly, Credits, Error, Info, Packet, Tag};
use proptest::prelude::*;
proptest! {
    #[test]
    fn packets(bytes in proptest::collection::vec(any::<u8>(),0..300),key in 0..16u8,more in any::<bool>()){
        let mut buf=[0;258];
        let packet=Packet{tag:Tag::Data(key),more,payload:&bytes};
        if let Ok(raw)=packet.encode(&mut buf){prop_assert_eq!(Packet::parse(raw),Ok(packet));}
        else{prop_assert!(bytes.len()>255);}
        if let Ok(p)=Packet::parse(&bytes){prop_assert_eq!(p.encode(&mut buf),Ok(bytes.as_slice()));}
        let _result=Info::parse(0x20,0,&bytes);
    }
}
#[test]
fn fragments() {
    let mut buf = [0; 4];
    let mut a = Assembly::new(&mut buf);
    let p = Packet {
        tag: Tag::Data(3),
        more: true,
        payload: &[1, 2],
    };
    assert_eq!(a.push(p), Ok(None));
    assert_eq!(
        a.push(Packet {
            tag: Tag::Data(2),
            ..p
        }),
        Err(Error::Sequence)
    );
    assert_eq!(
        a.push(Packet {
            payload: &[1, 2, 3],
            ..p
        }),
        Err(Error::Space)
    );
    assert_eq!(
        a.push(Packet { more: false, ..p }),
        Ok(Some(&[1, 2, 1, 2][..]))
    );
}
#[test]
fn credit() {
    let mut c = Credits::new(1);
    c.take().unwrap();
    assert_eq!(c.take(), Err(Error::Credit));
    c.replenish(2, &[2, 1, 13, 2, 4]).unwrap();
    assert_eq!(c.replenish(2, &[2, 2, 1, 2, 255]), Err(Error::Credit));
    assert_eq!(c.available(), Some(4));
    let mut unlimited = Credits::new(255);
    unlimited.take().unwrap();
    assert_eq!(unlimited.available(), None);
}
#[test]
fn capabilities() {
    let v1 = [0, 1, 0, 0, 0, 2, 1, 2, 4, 0, 4, 64, 0, 0, 2, 1, 2, 3, 4];
    let v2 = [0, 1, 0, 0, 0, 4, 0, 4, 64, 0, 0, 0, 0, 2, 1, 0, 2, 2, 4, 5];
    let a = Info::parse(0x10, 0, &v1).unwrap();
    let b = Info::parse(0x20, 2, &v2).unwrap();
    assert_eq!(Info { version: 0x20, ..a }, b);
    assert_eq!(b.interfaces, 6);
    for end in 0..v2.len() {
        assert!(Info::parse(0x20, 2, &v2[..end]).is_err());
    }
}
