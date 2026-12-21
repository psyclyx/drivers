//! Independent search for legal placements and overflow arithmetic.
use arm_pmu::{
    Detected, Event, Filter, Unit, Width,
    regs::{self, CPU_CYCLES},
    wire::event_bitmap,
};
use proptest::prelude::*;
fn caps(n: u8, long: bool, cycle: bool) -> Detected {
    Detected {
        unit: Unit::Core,
        version: if long { 6 } else { 4 },
        counters: n,
        cycle,
        long,
        common: 0,
        extended: 0,
        pmmir: 0,
        activity: 0,
        implementer: 0,
        id: 0,
    }
}
proptest! {
#[test]
fn place(n in 0u8..=31,long:bool,cycle:bool,used:u32,kind in 0usize..3,cycles:bool,avoid:bool,raw:u64,delta:u64){
 let d=caps(n,long,cycle);
 let width=[Width::Native,Width::Short,Width::Long][kind];
 let event=Event{width,..Event::raw(if cycles{CPU_CYCLES}else{7})};
 let dedicated=cycles && cycle && !avoid && used & 0x8000_0000 == 0;
 let pair=width==Width::Long && !long && !dedicated;
 let expected=if dedicated{Some(31)}else{(0..n).find(|&i|used&(1<<i)==0&&(!pair||i%2==1&&used&(1<<(i-1))==0))};
 let actual=d.allocate(used,event,avoid);
 prop_assert_eq!(actual.as_ref().ok().map(|l|l.index()),expected);
 if let Ok(l)=actual{
 let narrow=width==Width::Short||width==Width::Native&&!dedicated&&!long;
 let modulus=1u128<<if narrow{32}else{64};
 prop_assert_eq!(l.mask(),(modulus-1)as u64);
 prop_assert_eq!(l.bits().count_ones(),1+u32::from(pair));
 prop_assert_eq!(l.period(event),(modulus/2-1)as u64);
 let current=((u128::from(raw)+u128::from(delta))%modulus)as u64;
 prop_assert_eq!(l.delta(current,l.encode(raw)),(u128::from(delta)%modulus)as u64);
 let high=if narrow&&(dedicated||long){u32::MAX}else if narrow{0}else{(raw>>32)as u32};
 prop_assert_eq!((l.encode(raw)>>32) as u32, high);
 }
}
#[test]
fn selector(code:u16,control in 0u8..8,threshold in 0u16..4096,levels in 0u8..8){
let event=Event{threshold,control,filter:Filter{kernel:levels&1!=0,user:levels&2!=0,hypervisor:levels&4!=0},..Event::raw(code)};
let expected=u64::from(code)+u64::from(levels&1==0)*(1<<31)+u64::from(levels&2==0)*(1<<30)+u64::from(levels&4!=0)*(1<<27)+(u64::from(threshold)<<32)+(u64::from(control)<<61);
prop_assert_eq!(event.selector(Unit::Core),expected);
prop_assert_eq!(event.selector(Unit::Dsu),u64::from(code));
}
#[test]
fn discovery(a:u64,b:u64,i in 0u16..64,bits in 0u32..16){
let words=[a,b];
let d=Detected{common:event_bitmap(words,false),extended:event_bitmap(words,true),pmmir:bits<<20,..caps(0,false,false)};
let selected=words[usize::from(i/32)];
prop_assert_eq!(d.advertised(i),Some(selected>>(i%32)&1==1));
prop_assert_eq!(d.advertised(0x4000+i),Some(selected>>(32+i%32)&1==1));
prop_assert_eq!(u32::from(d.max_threshold()),(2u32.pow(bits)-1).min(4095));
prop_assert_eq!(regs::pmevcntr(i as u8).map(arm_pmu::regs::Register::encoding),(i<31).then_some(0xdf40+i));
prop_assert_eq!(regs::pmevtyper(i as u8).map(arm_pmu::regs::Register::encoding),(i<31).then_some(0xdf60+i));
}
}
