//! Topology invariants and independent AXI decoding.
use exynos_itmon::{
    Detection, Direction, Frozen, Group, Path, Record, Timeout,
    zuma::{GROUPS, MAX_NODES, client},
};
use proptest::prelude::*;
use std::collections::BTreeSet;
#[test]
fn topology() {
    let mut total = 0;
    for group in GROUPS {
        let mut controls = BTreeSet::new();
        let mut timers = BTreeSet::new();
        let mut mask = 0;
        assert!(group.nodes().len() <= MAX_NODES);
        for (i, n) in group.nodes().iter().enumerate() {
            assert_eq!(group.named(n.name), Some(n));
            assert_eq!(n.group, group);
            assert_eq!(usize::from(n.id), i);
            assert_eq!(group.path().lookup(n.eid), Some(n));
            assert!(controls.insert((n.initiator(), n.check)));
            assert!(n.check < 17);
            if let Some(slot) = n.timeout {
                assert!(!n.initiator());
                assert!(slot < 13 && timers.insert(slot));
                assert_eq!(group.timer(slot), Some(n));
            }
            mask |= n.mask();
            total += 1;
        }
        assert_eq!(group.mask(), mask);
    }
    assert_eq!(total, 127);
    assert_eq!(Path::Config.lookup(0).unwrap().name, "BOOKER");
    assert_eq!(Path::Data.lookup(0).unwrap().name, "CPU0");
    for (d, c) in GROUPS[..5].iter().zip(&GROUPS[5..]) {
        assert_eq!(d.nmi_mask(), c.nmi_mask());
        assert_eq!(d.nmi_mask().count_ones(), 1);
    }
}
#[test]
fn return_paths() {
    for i in 0..4u8 {
        let dest = format!("NOCL0_M{i}");
        assert_eq!(Path::Data.port(0, &dest), Some(format!("CPU{i}").as_str()));
        assert_eq!(Path::Data.port(7, &dest), Some(format!("G3D{i}").as_str()));
        assert_eq!(Path::Data.port(46, &dest), Some("HSI1"));
    }
    assert_eq!(Path::Config.port(0x37, "MFC"), None);
    assert_eq!(Path::Config.port(0x34, "MFC"), Some("BOOKER"));
    assert_eq!(client("CSSYS", 0), Some("CORESIGHT (AXI-M1)"));
    assert_eq!(client("TNR3", 1), Some("GTNR_MERGE (M5)"));
    assert_eq!(client("TNR5", 1), Some("SYSMMU_S2_TNR"));
    assert_eq!(client("HSI1", 2), Some("PCIE_GEN3_0"));
}
proptest! {
    #[test]
    fn axi(raw:[u32;7],index:u8,bank:u8){
        let record=Record{group:Group::Nocl0Data,raw,enabled:0};
        let direction=record.direction();
        prop_assert_eq!(direction==Direction::Write,raw[0]&4096!=0);
        let frozen=Frozen{group:record.group,raw,bank,direction,index};
        let a=record.transfer();
        let b=frozen.transfer();
        prop_assert_eq!(a.address,u64::from(raw[2])+u64::from(raw[3]%65536)*(1<<32));
        prop_assert_eq!(b.address,u64::from(raw[3])+u64::from(raw[2]%65536)*(1<<32));
        prop_assert_eq!(u32::from(a.bytes()),(1+((raw[3]>>16)%16))*(1<<((raw[3]>>28)%8)));
        prop_assert_eq!(u32::from(b.bytes()),(1+((raw[4]>>4)%16))*(1<<((raw[4]>>16)%8)));
        prop_assert_eq!(a.user.rotate_left(32),b.user);
        prop_assert_eq!((a.burst,a.protection),(b.protection,b.burst));
        if let Some(n)=frozen.target(){
            prop_assert_eq!(n.group,record.group);
            prop_assert!(n.timeout.is_some());
        }
    }
    #[test]
    fn limits(start in 0..1u64<<49,end in 0..1u64<<49,ticks in 0..1u32<<29,freeze:bool){
        let window=Detection{start,end}.words();
        prop_assert_eq!(window.is_ok(),start<=end&&end<1<<48);
        if let Ok([a,b,c])=window{
            prop_assert_eq!(u64::from(a)+(u64::from(c%65536)<<32),start);
            prop_assert_eq!(u64::from(b)+(u64::from(c>>16)<<32),end);
        }
        let timer=Timeout{ticks,freeze}.word();
        prop_assert_eq!(timer.is_ok(),(1..1<<28).contains(&ticks));
        if let Ok(raw)=timer{prop_assert_eq!(raw,16*ticks+2*u32::from(freeze)+1);}
    }
}
