//! Command layout and key table allocation.
use proptest::prelude::*;
use qcom_hwkm::{
    Binding, Wrapped, wire,
    wire::{Header, access, physical},
};
#[test]
fn formats() {
    for n in 0..=105 {
        let bytes = [0; 105];
        assert_eq!(Wrapped::parse(&bytes[..n]).is_ok(), n == 68 || n == 100);
    }
    assert!(Wrapped::parse(&[0xff; 68]).is_err());
    assert!(Wrapped::parse(&[0; 100]).unwrap().prefixed());
    assert!(!Wrapped::parse(&[0; 68]).unwrap().prefixed());
    assert!(Header::parse(0x1000_0157).is_none());
    assert!(Header::parse(7).is_none());
    assert!(Header::parse(0x1000_0148).is_none());
    let mut h = Header::parse(0x1000_0147).unwrap();
    h.length = 32;
    assert!(h.pack().is_none());
    h.context = 32;
    h.length = 2;
    assert!(h.pack().is_none());
}
#[test]
fn limits() {
    assert_eq!(physical(64), Some(138));
    assert_eq!(physical(65), None);
    assert_eq!(access(65, 0), 0xffff_fc00);
    assert_eq!(access(65, 1), u32::MAX);
    assert_eq!(access(65, 4), 0x43fff);
    assert_eq!(access(1, 5), 0);
    assert_eq!(access(100, 2), 0);
}
proptest! {
#[test]
fn encoded(v in any::<u32>()){
if let Some(h)=Header::parse(v){prop_assert_eq!(h.pack(),Some(v));}
}
#[test]
fn config(slot in any::<u8>(),capability in any::<u8>(),size_mask in any::<u8>()){
let got=wire::config(Binding{slot,capability,size_mask});
prop_assert_eq!(got.is_some(),slot<65&&size_mask.is_power_of_two());
if let Some(v)=got{prop_assert_eq!(v.to_le_bytes(),[size_mask,capability,0,128]);}
}
#[test]
fn grants(q in 0u8..=65,n in 0usize..160){
let wanted=(10..10+2*usize::from(q)).contains(&n)||matches!(n,140|141|146);
prop_assert_eq!(access(q,n/32)&(1<<(n%32))!=0,wanted);
}
}
