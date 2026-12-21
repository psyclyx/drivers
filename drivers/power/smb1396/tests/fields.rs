//! Independent arithmetic for the power supply API.
use proptest::prelude::*;
use smb1396::{
    Irq, Limits, Path, Plan, Request, Status,
    taper::{Progress, Sample, Taper, Votes},
    wire,
};
#[test]
fn source_paths() {
    assert_eq!(
        Request::for_path(Path::Pps(2_000_000), 2_100_000).target_ua,
        2_500_000
    );
    assert_eq!(
        Request::for_path(Path::Battery(4_500_000), 3_000_000).target_ua,
        2_250_000
    );
    assert_eq!(
        Request::for_path(Path::Wireless(1_400_000), 2_000_000).target_ua,
        1_400_000
    );
    let req = Request::for_path(Path::QuickCharge3(5_000_000), 8_000_000);
    assert_eq!(
        Limits::DEVICE.plan(req, true),
        Ok(Plan {
            primary_ua: 5_000_000,
            secondary_ua: 0
        })
    );
    let req = Request::for_path(Path::Direct(u32::MAX), u32::MAX);
    assert_eq!(
        Limits::DEVICE.plan(req, true),
        Ok(Plan {
            primary_ua: 5_000_000,
            secondary_ua: 5_000_000
        })
    );
    let cfg = Limits {
        minimum_ua: 1_000_001,
        maximum_ua: 1_049_999,
    };
    assert!(!cfg.valid());
}
#[test]
fn taper() {
    let mut p = Progress::default();
    let t = Taper::LINUX;
    let mut sample = Sample {
        voltage_uv: 4_100_000,
        charge_ua: 3_400_000,
        main_ua: 300_000,
        cc: true,
        adaptive: true,
        paired: true,
    };
    let v = t.step(&mut p, sample);
    assert!(v.single && !v.disable);
    assert_eq!(v.charge_ua, Some(3_200_000));
    assert_eq!(v.main_ua, Some(500_000));
    sample.charge_ua = 2_300_000;
    let v = t.step(&mut p, sample);
    assert!(v.disable);
    sample.voltage_uv += 10_000;
    assert_eq!(t.step(&mut p, sample), Votes::default());
}
proptest! {
#[test]
fn limits(target in 0..14_000_000u32,budget in 0..12_000_000u32,both in any::<bool>(),minimum in 1_000_000..3_000_000u32,maximum in 3_100_000..=5_000_000u32){
let cfg=Limits{minimum_ua:minimum,maximum_ua:maximum};
let actual=cfg.plan(Request::for_path(Path::Direct(target),budget),both).unwrap();
let total=(target*21/20).min(budget);
let minimum=minimum.div_ceil(50_000)*50_000;
let dual=both&&total>=minimum*2;
let per=(total/if dual{2}else{1}).min(maximum);
let expected=if per<minimum{0}else{per-per%50_000};
prop_assert_eq!(actual.primary_ua,expected);
prop_assert_eq!(actual.dual(),dual);
prop_assert!(actual.primary_ua+actual.secondary_ua<=budget);
prop_assert_eq!(wire::input((expected/50_000) as u8),expected);
}
#[test]
fn current(raw in any::<i32>()){
let ua=2_850_000+i64::from(raw)*85/8;
if (0..=6_350_000).contains(&ua){prop_assert_eq!(wire::current(raw),Ok(ua as i32));}else{prop_assert!(wire::current(raw).is_err());}
}
#[test]
fn supply(first in any::<u8>(),second in any::<u8>(),mode in any::<u8>(),vin in any::<u8>(),fault in any::<u8>(),old in any::<u8>()){
let lines=Irq{first,second};
let s=Status{mode,vin,fault,lines,..Status::default()};
prop_assert_eq!(s.status1(),(second&32) | (u8::from(second&64!=0)*2)|u8::from(second&128!=0));
let status2=(mode&128)|((vin&8)<<3)|((vin&2)<<4)|((fault&6)<<1)|u8::from(mode&64==0&&second&2==0);
prop_assert_eq!(s.status2(),status2);
let summary=((second&32)*2) | (first&8) | ((first&2)*2) | (u8::from(first&0xa0!=0)*2)|u8::from(second&0xc0!=0);
prop_assert_eq!(lines.summary(),summary);
let extra=Irq{first:old,second:old};
prop_assert_eq!(lines.union(extra).summary(),lines.summary()|extra.summary());
}
}
