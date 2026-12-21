//! Bit-level reference independent of the byte decoder.
use nvmem::Cell;
use proptest::prelude::*;
#[test]
fn boundaries() {
    assert!(Cell::bytes(0, 0).is_none());
    assert!(Cell::bytes(0, 9).is_none());
    assert!(Cell::bytes(u32::MAX, 2).is_none());
    assert_eq!(
        Cell::bytes(u32::MAX, 1).unwrap().extract(&[0xff]),
        Some(255)
    );
    assert!(Cell::bits(0, 8, 1, 64).is_none());
    assert!(Cell::bits(0, 16, 0, 65).is_none());
    let field = Cell::bits(0xff, 9, 7, 64).unwrap();
    assert_eq!(field.size(), 9);
    assert_eq!(field.extract(&[0xff; 8]), None);
    assert_eq!(field.extract(&[0xff; 9]), Some(u64::MAX));
}
proptest! {
#[test]
fn scalar(data in any::<[u8;16]>(),first in 0..128u32,width in 0..=72u8){
let cell=Cell::bits(0,16,first,width);
prop_assert_eq!(cell.is_some(),width>0&&width<=64&&first+u32::from(width)<=128);
if let Some(c)=cell{
let mut expected=0;
for i in 0..width{
let bit=first as usize+usize::from(i);
expected|=u64::from((data[bit/8]>>(bit%8))&1)<<i;
}
prop_assert_eq!(c.extract(&data[c.offset() as usize..]),Some(expected));
}
}
}

proptest! {
 #[test]
 fn insert(data in any::<[u8;16]>(),first in 0..64u32,width in 1..=64u8,value:u64){
 let cell=Cell::bits(0,16,first,width).unwrap();
 let value=value & (u64::MAX>>(64-width));
 let offset=cell.offset() as usize;
 let mut encoded=data;
 let mut expected=data;
 for i in 0..width{
 let bit=first as usize+usize::from(i);
 let byte=&mut expected[bit/8];
 *byte=(*byte & !(1<<(bit%8))) | ((((value>>i)&1) as u8)<<(bit%8));
 }
 prop_assert!(!cell.insert(&mut encoded[offset..offset+cell.size()-1],value));
 if width<64{prop_assert!(!cell.insert(&mut encoded[offset..],1<<width));}
 prop_assert_eq!(encoded,data);
 prop_assert!(cell.insert(&mut encoded[offset..],value));
 prop_assert_eq!(encoded,expected);
 prop_assert_eq!(cell.extract(&encoded[offset..]),Some(value));
 }
}
