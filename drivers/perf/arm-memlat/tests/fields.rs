//! Compare integer arithmetic, mapping and filters to direct reference calculations.
use arm_memlat::{
    Cache, Decrease, Events, Filter, Point, Policy, Rule, Sample, Stall, Table, Unit,
    governor::{fraction, frequency},
};
use clock::Demand;
use hw::Instant;
use perf::Event;
use proptest::prelude::*;
proptest! {
#[test]
fn arithmetic(raw:u64,old:u64,den:u64,hz:u32){
 let modulus=1u128<<64;
 let n=u128::from(raw);
 let div=|scale:u64|(n*u128::from(scale)).checked_div(u128::from(den)).unwrap_or(0).min(u128::from(u32::MAX))as u32;
 prop_assert_eq!(frequency(raw,den),div(1000));
 prop_assert_eq!(fraction(raw,den),div(10_000));
 prop_assert_eq!(Decrease::Wrap.delta(raw,old),((n+modulus-u128::from(old))%modulus)as u64);
 prop_assert_eq!(Decrease::Restart.delta(raw,old),raw.checked_sub(old).unwrap_or(raw));
 prop_assert_eq!(Unit::Kilohertz.demand(hz),if hz==0{Demand::Off}else{Demand::Rate(u64::from(hz)*1000)});
 prop_assert_eq!(Unit::Hertz.demand(hz),if hz==0{Demand::Off}else{Demand::Rate(u64::from(hz))});
}
#[test]
fn tables(mut keys in prop::collection::vec(1u32..5000,1..20),x in 0u32..6_000_000){
    keys.sort_unstable();keys.dedup();
    let p=keys.iter().map(|k|Point{khz:1000*k+900,target:*k}).collect::<Vec<_>>();
    for rule in [Rule::FloorKhz,Rule::FloorMhz,Rule::CeilingMhz]{
        let table=Table::new(rule,&p).unwrap();
        let expected=match rule{
            Rule::FloorKhz=>p.iter().rev().find(|p|p.khz<=x).map_or(0,|p|p.target),
            Rule::FloorMhz=>keys.iter().copied().rev().find(|&k|k<=x/1000).unwrap_or(0),
            Rule::CeilingMhz if x<1000=>0,
            Rule::CeilingMhz=>keys.iter().find(|&&k|k>=x/1000).copied().unwrap_or(*keys.last().unwrap()),
        };
        prop_assert_eq!(table.lookup(x),expected);
    }
}
#[test]
fn filtering(cycles in 1u64..100_000_000,inst in 0u64..100_000_000,miss in 0u64..100_000,stall in 0u64..100_000_000,threshold in 0u16..=10_000,limit in 1u32..10_000,age:u64){
    let latency=Table::new(Rule::FloorKhz,&[Point{khz:1,target:20}]).unwrap();
    let base=Some(Table::new(Rule::FloorKhz,&[Point{khz:1,target:10}]).unwrap());
    let p=Policy{latency,base,idle_depth:0,filter:Some(Filter{cache:Cache::L2,stall:Stall::Memory,ratio:limit,floor:threshold,writeback:None})};
    let e=Events{l2:Some(Event::Raw(0x17)),..Events::AMU};
    let delta=e.decode([cycles,inst,7,stall,miss,8,9,1]);
    let s=Sample{end:Instant::from_nanos(1000),elapsed_us:1000,idle:0,delta};
    prop_assert_eq!(s.fresh(Instant::from_nanos(age),300),(1000..=301_000).contains(&age));
    let out=p.evaluate(s).unwrap();
    let ratio=inst/miss.max(1);
    prop_assert_eq!(out.ratio,ratio);
    prop_assert_eq!(out.target,if ratio<=u64::from(limit)&&stall*10_000>=cycles*u64::from(threshold){20}else{10});
}
}
#[test]
fn boundaries() {
    let first = Point {
        khz: 1000,
        target: 100,
    };
    let adjacent = Point {
        khz: 1001,
        target: 101,
    };
    for r in [Rule::FloorMhz, Rule::FloorKhz, Rule::CeilingMhz] {
        assert!(Table::new(r, &[]).is_err());
        assert!(Table::new(r, &[first, first]).is_err());
        assert!(
            Table::new(
                r,
                &[
                    first,
                    Point {
                        khz: 2000,
                        target: 50
                    }
                ]
            )
            .is_err()
        );
        assert_eq!(
            Table::new(r, &[first, adjacent]).is_ok(),
            r == Rule::FloorKhz
        );
    }
    for d in [0, 1, 2, u64::MAX] {
        let a = frequency(u64::MAX, d);
        let b = fraction(u64::MAX, d);
        assert_eq!(
            a,
            match d {
                0 => 0,
                u64::MAX => 1000,
                _ => u32::MAX,
            }
        );
        assert_eq!(
            b,
            match d {
                0 => 0,
                u64::MAX => 10_000,
                _ => u32::MAX,
            }
        );
    }
}
