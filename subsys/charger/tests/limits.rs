//! Integer supply arithmetic and programmable limits.
use charger::{Envelope, Input, Limits, Point};
use proptest::prelude::*;

proptest! {
    #[test]
    fn power_is_conservative(uv:u32,ua:u32){
        let p=Point{uv,ua};
        let raw=u128::from(uv)*u128::from(ua);
        prop_assert_eq!(u128::from(p.microwatts()),raw.div_ceil(1_000_000));
    }
    #[test]
    fn exact_highest_current(max_uv:u32,max_ua:u32,max_uw:u32,uv:u32){
        let limits=Limits{max_uv,max_ua,max_uw};
        let ua=limits.current(uv);
        if ua!=0{let point=Point{uv,ua};prop_assert!(limits.allows(point));}
        if let Some(next)=ua.checked_add(1){
            let more=Point{uv,ua:next};
            prop_assert!(!limits.allows(more));
        }
    }
    #[test]
    fn clipping_never_increases_draw(uv in 2_000_000u32..24_000_000,ua in 1u32..8_000_000,step_uv in 0u32..300_000,step_ua in 0u32..250_000){
        let e=Envelope{input:Input::Usb,min_uv:3_200_000,step_uv,step_ua,
            limits:Limits{max_uv:21_000_000,max_ua:5_000_000,max_uw:45_000_000}};
        if let Some(out)=e.floor(Point{uv,ua}){
            prop_assert!(e.allows(out));
            prop_assert!(out.uv<=uv && out.ua<=ua);
            prop_assert_eq!(e.floor(out),Some(out));
        }
    }
}
#[test]
fn no_wrapping_or_division_by_zero() {
    let limits = Limits {
        max_uv: u32::MAX,
        max_ua: u32::MAX,
        max_uw: u32::MAX,
    };
    let p = Point {
        uv: u32::MAX,
        ua: u32::MAX,
    };
    assert!(!limits.allows(p));
    assert_eq!(limits.current(0), 0);
    assert_eq!(limits.current(1), u32::MAX);
    let mut e = Envelope {
        input: Input::Wireless,
        min_uv: 1,
        step_uv: 1,
        step_ua: 0,
        limits,
    };
    assert_eq!(e.floor(p), None);
    e.step_ua = 1;
    assert_eq!(
        e.floor(p),
        Some(Point {
            uv: u32::MAX,
            ua: 1_000_000
        })
    );
}
#[test]
fn pack_units() {
    assert_eq!(charger::Pack::new(0, 0, 0, 300), None);
    assert_eq!(charger::Pack::new(4_000_000, 0, 0, 10_001), None);
    let p = charger::Pack::new(3_951_400, -300_700, -2_300, 6_579).unwrap();
    assert_eq!((p.percent(), p.soc()), (65, 6579));
    assert_eq!(p.current_ua, -300_700);
    assert_eq!(p.temperature_mc, -2300);
}
