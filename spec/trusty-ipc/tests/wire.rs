//! Independent layouts and malformed control records.
use proptest::prelude::*;
use trusty_ipc::{Config, Control, HEADER, Header, MAX_CONTROL, NAME, OBJECT, Object, Response};
proptest! {
#[test]
fn framing(bytes in 0usize..70000,count in 0usize..3000,src in any::<u32>(),dst in any::<u32>()){
let h=Header::new(src,dst,bytes,count);
let total=bytes+24*count;
prop_assert_eq!(h.is_some(),u16::try_from(total).is_ok());
if let Some(h)=h{
let mut v=Vec::new();
v.extend(src.to_le_bytes());v.extend(dst.to_le_bytes());v.extend([0,0]);v.extend((count as u16).to_le_bytes());v.extend((total as u16).to_le_bytes());v.extend([0,0]);
prop_assert_eq!(&h.bytes()[..],v.as_slice());
prop_assert_eq!(h.payload(),Some(bytes));
prop_assert_eq!(Header::read(&h.bytes(),HEADER+total),Some(h));
prop_assert_eq!(Header::read(&h.bytes(),HEADER+total+1),None);
}
}
#[test]
fn handles(data in any::<[u8;OBJECT]>()){
let a=Object::read(&data);
prop_assert_eq!(a.bytes(),data);
prop_assert_eq!(&a.tag.to_le_bytes()[..],&data[16..24]);
}
#[test]
fn connection(bytes in any::<[u32;5]>()){
let [target,status,remote,max_size,max_count]=bytes;
let msg=Control::Response(Response{target,status,remote,max_size,max_count});
let mut v=Vec::new();
for item in [4,20,target,status,remote,max_size,max_count]{v.extend(item.to_le_bytes());}
let mut buf=[0;28];prop_assert_eq!(msg.write(&mut buf),Some(28));
prop_assert_eq!(buf.as_slice(),v.as_slice());
prop_assert_eq!(Control::read(&v),Some(msg));
}
#[test]
fn configs(bytes in any::<[u8;40]>()){
let cfg=Config::read(&bytes);
prop_assert_eq!(cfg.size,u32::from_le_bytes(bytes[..4].try_into().unwrap()));
prop_assert_eq!(cfg.alignment,u32::from_le_bytes(bytes[4..8].try_into().unwrap()));
prop_assert_eq!(&cfg.name[..],&bytes[8..]);
}
#[test]
fn names(name in proptest::collection::vec(any::<u8>(),0..260)){
let mut b=[0x55;MAX_CONTROL];
let req=Control::Connect(&name);
let n=req.write(&mut b);
prop_assert_eq!(n.is_some(),!name.is_empty()&&name.len()<NAME&&!name.contains(&0));
if n.is_some(){prop_assert_eq!(Control::read(&b),Some(req));prop_assert_eq!(b[8+name.len()],0);}
}
}
#[test]
fn controls() {
    for msg in [
        Control::Online,
        Control::Offline,
        Control::Disconnect(44),
        Control::Release(0x1_0000_0001),
        Control::Connect(b"app"),
    ] {
        let mut b = [0; MAX_CONTROL];
        let n = msg.write(&mut b).unwrap();
        assert_eq!(Control::read(&b[..n]), Some(msg));
        for i in 0..n {
            assert_eq!(Control::read(&b[..i]), None);
        }
        b[4] ^= 1;
        assert_eq!(Control::read(&b[..n]), None);
    }
    let mut bad = Header::new(1, 2, 12, 0).unwrap().bytes();
    bad[10] = 1;
    assert_eq!(Header::read(&bad, 28), None);
    assert!(Header::new(0, 0, usize::MAX, usize::MAX).is_none());
}
