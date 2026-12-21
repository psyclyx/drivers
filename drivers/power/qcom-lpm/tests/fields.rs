//! Compare field layout and relative time against wide arithmetic.
use proptest::prelude::*;
use qcom_lpm::{Encoding, Level, Timing, wire::ticks};
use smccc::psci::Format;
proptest! {
#[test]
fn layout(shift in 0u8..32,mask in 0u32..4096,cpu in 0u32..32,parent in proptest::option::of(0u32..1024),reset:bool){
    let enc=Encoding{shift,mask};
    let cpu_level=Level{id:cpu,reset,broadcast:false,timing:Timing{entry_us:0,exit_us:0,minimum_us:0}};
    let result=enc.power(cpu_level,parent).and_then(|s|s.encode(Format::Extended));
    let field=u64::from(mask)<<shift;
    let valid=shift<24 && field<(1<<24) && field&u64::from(cpu)==0 && parent.is_none_or(|p|p&!mask==0);
    let expected=cpu.wrapping_add(parent.unwrap_or(0)<<shift) | (u32::from(shift>0&&parent.is_some())<<24) | (u32::from(reset)<<30);
    prop_assert_eq!(result,valid.then_some(expected));
}
#[test]
fn countdown(ns in prop_oneof![0u64..300_000_000_000,any::<u64>()]){
    let cycles=(ns/1250)*24+(ns%1250)*24/1250;
    prop_assert_eq!(u64::from(ticks(ns)),cycles.min(u64::from(u32::MAX)));
}
}
