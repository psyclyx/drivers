//! Current rounding, demand selection and mixed thermal/source requests.
use charger::{Input, Pack, Point, Route};
use google_cpm::{Ceiling, Controller, Reason, State, Taper};
use google_cpm_model::{GOAL, PROFILE, Rig, TEST, check, clock, request};
use hw::time::s;
use proptest::prelude::*;
use thermal::Cooling;
proptest! {
    #[test]
    fn exact_demand_window(v in 1u32..=5_000_000,soc in 0u16..=10_000,uv in any::<u32>(),
        ua in any::<u32>(), running in any::<bool>(),held in any::<bool>(),demand in any::<u32>()){
        let pack=Pack::new(v,0,0,soc).unwrap();
        let mut limits=PROFILE.direct;
        limits.demand_uw=demand;
        let range=if running{3_400_000..=4_380_000}else{3_550_000..=4_200_000};
        let min=if held{1_800_000}else{1_500_001};
        let allowed=range.contains(&v)&&ua>=min&&(running||soc<8500&&v<uv)
            &&u128::from(ua)*u128::from(uv)>u128::from(demand)*1_000_000;
        prop_assert_eq!(limits.eligible(pack,Point{uv,ua},running,held),allowed);
    }
    #[test]
    fn conventional_clamps(uv in 0u32..=18_000_000,ua in any::<u32>(),fixed in any::<u32>(),
        buck in any::<u32>(),icl in any::<u32>()){
        let mut g=GOAL;
        g.charge_ua=ua;
        g.fixed=Point{uv,ua:fixed};
        let cap=Ceiling{buck_ua:buck,input_ua:icl,..Ceiling::OPEN};
        let load=PROFILE.conventional(g,cap);
        let input=if (1..=12_000_000).contains(&uv){
            (15_000_000_000_000u64/u64::from(uv)).min(2_000_000) as u32
        }else{0};
        let charge=ua.min(buck).min(2_500_000);
        let permitted=input.min(icl).min(fixed);
        prop_assert_eq!(load.is_some(),charge>=200_000&&permitted>=100_000);
        if let Some(load)=load{
            prop_assert_eq!(load.input_ua,permitted);
            prop_assert_eq!(load.charge_ua,charge);
        }
    }
    #[test]
    fn taper_never_increases(uv in any::<u32>(),ua in any::<u32>(),margin in any::<u32>(),
        step in any::<u32>(),count in any::<u16>()){
        let mut goal=GOAL;
        goal.float_uv=uv;
        goal.charge_ua=ua;
        let cfg=Taper{min_uv:0,max_ua:0,grace:0,steps:u16::MAX,step_ua:step,margin_uv:margin,interval:s(5)};
        let next=cfg.apply(goal,count);
        let delta=(u64::from(step)*u64::from(count)).min(u64::from(ua)/2);
        prop_assert_eq!(u64::from(next.charge_ua),u64::from(ua)-delta);
        prop_assert_eq!(next.float_uv,if count==0{uv}else{uv.saturating_sub(margin)});
    }
    #[test]
    fn interleaved_votes(steps in proptest::collection::vec((any::<bool>(),0u32..4,any::<bool>()),1..30)){
        let h=clock();
        let mut rig=Rig::default();
        let mut c=Controller::new(TEST).unwrap();
        h.run(rig.bind().start(&mut c,&h,None)).unwrap();
        for (usb,level,direct) in steps{
            let input=if usb{Input::Usb}else{Input::Wireless};
            let mut req=request(h.now(),input);
            let mut backup=GOAL;
            backup.program=None;
            req.usb=Some(if usb&&direct{GOAL}else{backup});
            req.wireless=Some(if !usb&&direct{GOAL}else{backup});
            let mut path=rig.bind();
            h.run(c.cooler(req).cool(&mut path,&h,level)).unwrap();
            prop_assert_eq!(c.level(),level);
            let state=c.state();
            if level==3{prop_assert_eq!(state,State::Idle);}
            prop_assert_eq!(rig.pump.on,state==State::Direct);
        }
        h.run(rig.bind().stop(&mut c,&h)).unwrap();
        prop_assert_eq!(rig.primary.0,Route::Off);
        prop_assert_eq!(check(&rig.log.actions),Ok(()));
    }
}
#[test]
fn simultaneous_attachments_prefer_the_ready_programmable_adapter() {
    let h = clock();
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    let mut req = request(h.now(), Input::Wireless);
    req.usb = Some(GOAL);
    let mut hw = rig.bind();
    hw.usb = None;
    let u = h.run(hw.service(&mut c, &h, req)).unwrap();
    assert_eq!(u.reason, Reason::Converting);
    assert_eq!(c.pending().unwrap().0, Input::Wireless);
    let u = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
    assert_eq!(u.state, State::Direct);
    assert_eq!(c.pending().unwrap().0, Input::Usb);
    h.run(rig.bind().stop(&mut c, &h)).unwrap();
    check(&rig.log.actions).unwrap();
}
#[test]
fn source_power_ceiling_too_low_for_direct() {
    let h = clock();
    let mut rig = Rig::default();
    rig.usb.envelope.limits.max_uw = 4_500_000;
    let mut c = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    let u = h
        .run(rig.bind().service(&mut c, &h, request(h.now(), Input::Usb)))
        .unwrap();
    assert_eq!(u.reason, Reason::Limited);
    assert_eq!(u.state, State::Buck);
    assert!(!rig.pump.on);
}
