//! Compare register frames to DEN0022E, 5.1 and 5.2.
use proptest::prelude::*;
use psci::{Error, Fault, Operation as Op, Reset};

const NATIVE: [u32; 21] = [
    0x8400_0000,
    0xc400_0001,
    0x8400_0002,
    0xc400_0003,
    0xc400_0004,
    0xc400_0005,
    0x8400_0006,
    0xc400_0007,
    0x8400_0008,
    0x8400_0009,
    0x8400_000a,
    0x8400_000b,
    0xc400_000c,
    0xc400_000d,
    0xc400_000e,
    0x8400_000f,
    0xc400_0010,
    0xc400_0011,
    0xc400_0012,
    0x8400_0013,
    0xc400_0014,
];
proptest! {
 #[test]
 fn call(index in 0usize..21,args:[u64;3],value:u64){
 let op=Op::ALL[index];
 let id=NATIVE[index];
 let wide=id>>30==3;
 let mut expected=[0;8];
 expected[0]=u64::from(id);
 for i in 0..3{expected[i+1]=if wide{args[i]}else{args[i]%0x1_0000_0000};}
 prop_assert_eq!(op.frame(args),expected);
 prop_assert_eq!(Op::parse(id),Some(op));
 let signed=if wide{value.cast_signed()}else{i64::from((value as u32).cast_signed())};
 if let Ok(n)=u64::try_from(signed){prop_assert_eq!(op.status(value),Ok(n));}
 else if signed< -9{prop_assert_eq!(op.status(value),Err(Error::Device(Fault::Status(signed))));}
 else{prop_assert!(op.status(value).is_err());}
 }
 #[test]
 fn reset(kind:u32,cookie:u64){
 let v=Reset::Vendor{kind,cookie}.encode();
 prop_assert_eq!(v,kind.checked_add(0x8000_0000).map(|t|[u64::from(t),cookie,0]));
 }
 #[test]
 fn parse(id:u32){
 prop_assert_eq!(Op::parse(id),NATIVE.iter().position(|&i|i==id).map(|i|Op::ALL[i]));
 }
}
