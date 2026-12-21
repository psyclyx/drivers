//! Independent arithmetic for capacity, range checks and page splits.
use at24::{Chip, Geometry};
use i2c::Addr;
use proptest::prelude::*;

const ALL: [Chip; 12] = [
    Chip::C01,
    Chip::C02,
    Chip::C04,
    Chip::C08,
    Chip::C16,
    Chip::C32,
    Chip::C64,
    Chip::C128,
    Chip::C256,
    Chip::C512,
    Chip::C1024,
    Chip::C2048,
];

proptest! {
    #[test]
    fn geometry_matches_capacity(i in 0_usize..12){
        let c=ALL[i];
        let capacity=128<<i;
        prop_assert_eq!(c.bytes(),capacity);
        prop_assert_eq!(c.address_len(),if i>=5 {2}else{1});
        prop_assert_eq!(c.bank_size()*u32::from(c.banks()),capacity);
        prop_assert!(c.banks().is_power_of_two()&&c.banks()<=8);
    }

    #[test]
    fn range_checks(i in 0_usize..12,offset in prop_oneof![any::<u32>(),0..262_145u32],len in prop_oneof![any::<usize>(),0..262_145usize]){
        let g=Geometry::new(ALL[i],Addr::new(0x50),16,128).unwrap();
        prop_assert_eq!(g.check(offset,len).is_ok(),u128::from(offset)+len as u128<=(128<<i));
    }

    #[test]
    fn chunk_is_the_maximal_legal_prefix(i in 0_usize..12,offset in any::<u32>(),len in any::<u32>(),
        exp in 0..=7u32,limit in 1..=128u16,write in any::<bool>()){
        let c=ALL[i];
        let page=1u16<<exp;
        let g=Geometry::new(c,Addr::new(0x50),page,limit).unwrap();
        let at=offset%c.bytes();
        let count=len%(c.bytes()-at)+1;
        let chunk=g.chunk(at,count as usize,write).unwrap();
        let bank=at/c.bank_size();
        let index=at%c.bank_size();
        let room=if write {u32::from(page)-index%u32::from(page)}else{c.bank_size()-index};
        prop_assert_eq!(chunk.len,count.min(u32::from(limit)).min(room) as usize);
        prop_assert_eq!(chunk.target.raw(),0x50+bank as u16);
        prop_assert_eq!(u32::from(chunk.index),index);
        let encoded=chunk.prefix().iter().fold(0u32,|a,x|a*256+u32::from(*x));
        prop_assert_eq!(encoded,index);
    }
}
