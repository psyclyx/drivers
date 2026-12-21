//! Independent node and CHI bitfield checks.
use google_booker::{
    Detail, Kind, Node,
    report::{ArrayCause, IoCause},
};
use proptest::prelude::*;
#[test]
fn causes() {
    for code in 0..16 {
        let Some(Detail::Hni(io)) = Detail::parse(Kind::Hni, code) else {
            panic!()
        };
        assert_eq!(matches!(io.cause, IoCause::Reserved(_)), code > 10);
        let Some(Detail::Hnf(cache)) = Detail::parse(Kind::Hnf, code) else {
            panic!()
        };
        let Some(Detail::Mtsx(tags)) = Detail::parse(Kind::Mtsx, code) else {
            panic!()
        };
        assert_eq!(
            matches!(cache.cause, ArrayCause::Reserved(_)),
            matches!(code, 0 | 6 | 9 | 13..=15)
        );
        assert_eq!(
            matches!(tags.cause, ArrayCause::Reserved(_)),
            matches!(code, 0 | 4 | 7 | 15)
        );
    }
}
proptest! {
    #[test]
    fn nodes(kind in 0u16..=20,lid in 0u16..132, route:u16){
        let node=Node{id:route,info:u64::from(lid)<<32|u64::from(route)<<16|u64::from(kind),address:0};
        prop_assert_eq!(node.logical(),lid);
        prop_assert_eq!(node.kind().managed(),matches!(kind,4|5|16));
        let expected=[6,4,5,7,u16::MAX,16].iter().position(|n|*n==kind).filter(|_|lid<64);
        prop_assert_eq!(node.slot().map(|s|usize::from(s.bank)),expected);
        if let Some(s)=node.slot(){prop_assert_eq!(s.bit(),Some(1<<lid));}
    }
    #[test]
    fn report(value:u64){
        let Some(Detail::Xp(xp))=Detail::parse(Kind::Xp,value)else{panic!()};
        let Some(Detail::Hni(io))=Detail::parse(Kind::Hni,value)else{panic!()};
        let Some(Detail::Hnf(home))=Detail::parse(Kind::Hnf,value)else{panic!()};
        let Some(Detail::Mtsx(memory))=Detail::parse(Kind::Mtsx,value)else{panic!()};
        let Some(Detail::Sbsx(bridge))=Detail::parse(Kind::Sbsx,value)else{panic!()};
        let bytes=value.to_le_bytes();
        prop_assert_eq!(xp.opcode,bytes[2]%128);
        prop_assert_eq!(xp.port,bytes[0]%8);
        prop_assert_eq!(xp.tlp,bytes[7]>=128);
        prop_assert_eq!(xp.target,u16::from_le_bytes([bytes[6],bytes[7]%8]));
        prop_assert_eq!(io.request,bridge.request);
        prop_assert_eq!(bridge.partial,bytes[2]%2==1);
        prop_assert_eq!(io.request.attributes,bytes[3]%16);
        prop_assert_eq!(io.request.size,bytes[3]/16%8);
        prop_assert_eq!(home.source,Some(io.request.source));
        prop_assert_eq!(home.corrected,u16::from_le_bytes([bytes[4],bytes[5]]));
        prop_assert_eq!(home.set,u16::from_le_bytes([bytes[6],bytes[7]%32]));
        prop_assert_eq!(memory.set,home.set);
        prop_assert_eq!(memory.overflow,xp.tlp);
    }
}
