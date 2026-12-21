//! Independent little-endian byte checks.
use arm_mpidr::{Cpu, mpidr_level};
use proptest::prelude::*;
proptest! {
 #[test]
 fn levels(x:u64, i:u8){
 let b=x.to_le_bytes();
 let a=[b[0],b[1],b[2],b[4]];
 let cpu=Cpu::from_mpidr(x);
 prop_assert_eq!(cpu.levels(),a);
 prop_assert_eq!(cpu,Cpu::new(a));
 prop_assert_eq!(cpu.packed(),u32::from_le_bytes(a));
 prop_assert_eq!(Cpu::from_affinity(x).is_some(),[b[3],b[5],b[6],b[7]]==[0;4]);
 prop_assert_eq!(mpidr_level(x,u32::from(i)),u64::from(a[usize::from(i.min(3))]));
 let mut group=b;
 for (n,p) in [0,1,2,4].into_iter().enumerate(){
   prop_assert_eq!(cpu.group(n as u8),Some(Cpu::from_mpidr(u64::from_le_bytes(group)).affinity()));
   group[p]=0;
 }
 prop_assert!(cpu.group(4).is_none());
 }
}
