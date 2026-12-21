//! NODE_INFO and 32-bit window independent of transport.
use arm_ci::{Kind, NodeInfo, address};
use proptest::prelude::*;
proptest! {
    #[test]
    fn identity(v:u64){
        let n=NodeInfo::parse(v);
        prop_assert_eq!(n.bits(),v % (1<<48));
        prop_assert_eq!(u64::from(n.id),(v/65536)%65536);
        prop_assert_eq!(u64::from(n.logical),(v>>32)%65536);
        let bank=match v as u16{6=>Some(0),4=>Some(1),5=>Some(2),7=>Some(3),16=>Some(5),_=>None};
        prop_assert_eq!(n.kind.bank(),bank);
        prop_assert_eq!(n.kind.managed(),matches!(v as u16,4|5|16));
    }
    #[test]
    fn window(base in 0..=1u64<<20,off in 0..1u32<<18,jitter in 0..2u32){
        let b=base<<14;
        let o=(off<<14)+jitter;
        prop_assert_eq!(address(b,o),u32::try_from(b+u64::from(o)).ok().filter(|_|jitter==0));
    }
}
#[test]
fn classes() {
    for i in 0..=u16::MAX {
        let kind = Kind::parse(i);
        assert_eq!(kind.code(), i);
        assert_eq!(
            !matches!(kind, Kind::Other(_)),
            matches!(i,1..=10|13|15..=17|0x100..=0x106)
        );
    }
}
