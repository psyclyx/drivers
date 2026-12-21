//! Shared physical limits, context-specific aggregation and recovery.
use hw::time::us;
use proptest::prelude::*;
use qcom_rpm_regulator::{
    Config, Controller, Error, Generation, Invalid, Key, Parameters, Request, Scope, State, Type,
};
use qcom_rpm_regulator_model::{Model, SWITCHER};
use regulator::{
    LinearRange,
    demand::{Consumer, Demand},
};
use rpm::Set::{Active, Sleep};
use sim::{DMA_BASE, FlatRegs, Sim};

const VOLTAGES: &[LinearRange] = &[LinearRange::new(500_000, 0, 100, 10_000)];
const BASE: Demand = Demand {
    enabled: true,
    voltage: Some((700_001, 900_000)),
    load_ua: Some(6200),
};
fn world(ty: Type) -> (Sim<FlatRegs>, Controller<3>, Model) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let cfg = Config {
        ty,
        enable_time: us(5),
        ..SWITCHER
    };
    let mut fw = Model::new(cfg);
    let mut rail = Controller::new(cfg);
    s.run(rail.start(&mut fw, &s)).unwrap();
    (s, rail, fw)
}

#[test]
fn active_and_sleep_ceilings_apply_to_raw_slots_too() {
    let (s, mut rail, mut fw) = world(Type::Smps);
    let mut c = rail.consumer(0, Scope::Active, VOLTAGES, 0).unwrap();
    {
        let f = c.demand(&mut fw, &hw::NopHal, BASE);
        hw::testing::assert_send(&f);
        println!("demand {}", size_of_val(&f));
        drop(f);
        s.run(c.demand(&mut fw, &s, BASE)).unwrap();
    }
    assert_eq!(fw.value(Active, Key::Voltage), Some(710_000));
    assert_eq!(fw.value(Active, Key::Current), Some(7));
    let higher = Parameters::EMPTY
        .with(Type::Smps, Key::Voltage, 920_000)
        .unwrap();
    let before = fw.backend.sent.len();
    assert_eq!(
        s.run(rail.set(&mut fw, &s, 2, Request::both(higher))),
        Err(Error::Invalid(Invalid::Voltage))
    );
    assert_eq!(before, fw.backend.sent.len());
    assert_eq!(rail.state(), State::Running);
    s.run(rail.set(
        &mut fw,
        &s,
        2,
        Request {
            scope: Scope::Sleep,
            params: higher,
        },
    ))
    .unwrap();
    assert_eq!(fw.value(Sleep, Key::Voltage), Some(920_000));
    assert_eq!(fw.value(Active, Key::Voltage), Some(710_000));
    let mut c = rail.consumer(0, Scope::Both, VOLTAGES, 0).unwrap();
    assert_eq!(
        s.run(c.demand(&mut fw, &s, BASE.relaxed())),
        Err(Error::Invalid(Invalid::Voltage))
    );
    s.run(c.demand(&mut fw, &s, Demand::OFF)).unwrap();
    s.run(rail.set(&mut fw, &s, 2, Request::both(higher)))
        .unwrap();
    assert_eq!(fw.value(Active, Key::Voltage), Some(920_000));
}
#[test]
fn resolve_summed_ldo_modes_and_retained_floor() {
    let (s, mut rail, mut fw) = world(Type::Ldo(Generation::Pmic5));
    let mut c = rail.consumer(0, Scope::Both, VOLTAGES, 10_000).unwrap();
    s.run(c.demand(&mut fw, &s, BASE)).unwrap();
    assert_eq!(fw.value(Active, Key::LdoMode), Some(4));
    let mut c = rail.consumer(1, Scope::Active, VOLTAGES, 10_000).unwrap();
    s.run(c.demand(&mut fw, &s, BASE)).unwrap();
    assert_eq!(fw.value(Active, Key::LdoMode), Some(7));
    assert_eq!(fw.value(Sleep, Key::LdoMode), Some(4));
    let before = fw.backend.sent.len();
    assert_eq!(
        s.run(c.demand(
            &mut fw,
            &s,
            Demand {
                load_ua: Some(u32::MAX),
                ..BASE
            }
        )),
        Err(Error::Invalid(Invalid::Load))
    );
    let mut c = rail.consumer(1, Scope::Active, VOLTAGES, 5000).unwrap();
    assert_eq!(
        s.run(c.demand(&mut fw, &s, BASE)),
        Err(Error::Invalid(Invalid::Load))
    );
    assert_eq!(fw.backend.sent.len(), before);
    let mut c = rail.consumer(1, Scope::Active, VOLTAGES, 10_000).unwrap();
    s.run(c.demand(&mut fw, &s, BASE.relaxed())).unwrap();
    assert_eq!(fw.value(Active, Key::LdoMode), Some(4));
    assert_eq!(fw.value(Active, Key::Voltage), Some(710_000));
    s.run(rail.remove(&mut fw, &s, 0)).unwrap();
    assert_eq!(fw.value(Active, Key::Enable), Some(1));
    assert_eq!(fw.value(Active, Key::Voltage), Some(500_000));
    s.run(rail.remove(&mut fw, &s, 1)).unwrap();
    assert_eq!(fw.value(Active, Key::Enable), None);
}

#[test]
fn invalid_and_unsatisfied_demands_never_reach_firmware() {
    let (s, mut rail, mut fw) = world(Type::Ldo(Generation::Pmic4));
    assert_eq!(
        rail.consumer(3, Scope::Both, &[], 0).err(),
        Some(Error::Invalid(Invalid::Client))
    );
    let mut c = rail.consumer(0, Scope::Both, VOLTAGES, 0).unwrap();
    for bounds in [(0, 0), (10, 5), (700_001, 709_999), (0, 1)] {
        let d = Demand {
            voltage: Some(bounds),
            ..Demand::ON
        };
        assert_eq!(
            s.run(c.demand(&mut fw, &s, d)),
            Err(Error::Invalid(Invalid::Voltage))
        );
    }
    assert_eq!(
        s.run(c.demand(&mut fw, &s, BASE)),
        Err(Error::Invalid(Invalid::Load))
    );
    assert_eq!(fw.backend.sent.len(), 0);
    s.run(c.demand(&mut fw, &s, Demand::ON)).unwrap();
}

#[test]
fn interrupt_restore_and_relax() {
    let (s, mut rail, mut fw) = world(Type::Smps);
    let mut c = rail.consumer(0, Scope::Both, VOLTAGES, 0).unwrap();
    s.run(c.demand(&mut fw, &s, BASE)).unwrap();
    let low = BASE.relaxed();
    // The active request has reached firmware before the ramp settles.
    assert!(s.run_within(us(1), c.demand(&mut fw, &s, low)).is_none());
    assert_eq!(rail.state(), State::Changing);
    assert_eq!(fw.value(Active, Key::Voltage), Some(500_000));
    s.run(rail.restore(&mut fw, &s)).unwrap();
    assert_eq!(fw.value(Active, Key::Voltage), Some(710_000));
    assert_eq!(fw.value(Active, Key::Current), Some(7));
    let mut c = rail.consumer(0, Scope::Both, VOLTAGES, 0).unwrap();
    s.run(c.demand(&mut fw, &s, low)).unwrap();
    assert_eq!(fw.value(Active, Key::Current), Some(0));
    assert_eq!(fw.value(Sleep, Key::Voltage), Some(500_000));
}

proptest! {
    #[test]
    fn intersect_ceilings(min in 500_000u32..=1_500_000,max in 500_000u32..=1_500_000){
        let(s,mut rail,mut fw)=world(Type::Smps);
        let mut c=rail.consumer(0,Scope::Both,VOLTAGES,0).unwrap();
        s.run(c.demand(&mut fw,&s,BASE)).unwrap();
        let mut c=rail.consumer(1,Scope::Both,VOLTAGES,0).unwrap();
        let d=Demand{voltage:Some((min,max)),..Demand::ON};
        let result=s.run(c.demand(&mut fw,&s,d));
        let target=(min.div_ceil(10_000)*10_000).max(710_000);
        prop_assert_eq!(result.is_ok(),target<=max.min(900_000));
        prop_assert_eq!(fw.value(Active,Key::Voltage),Some(if result.is_ok(){target}else{710_000}));
    }
}
