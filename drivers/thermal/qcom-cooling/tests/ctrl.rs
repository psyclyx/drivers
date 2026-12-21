//! Firmware band protocol, vote lifetimes and cancellation.
use core::{
    pin::pin,
    task::{Context, Waker},
};
use hw::{Kind, NopHal, hal::block_on, time::us};
use proptest::prelude::*;
use qcom_cooling::{Config, Controller, Error, Fault, Invalid, Rail, State, Temperature};
use qcom_cooling_model::{Injection, Model, ModelConfig, Slot};
use qcom_rpm_regulator::{Controller as Supply, Key, Scope};
use qcom_rpm_regulator_model::{Model as Firmware, SWITCHER};
use sim::{DMA_BASE, FlatRegs, Sim};
use thermal::{Connection, Cooling};

fn run<F: Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected yield"))
}

#[test]
fn lifecycle() {
    let mut dev = Controller::new(Temperature);
    let mut fw = Model::new(ModelConfig::default());
    let h = NopHal;
    assert_eq!(dev.maximum(), 7);
    assert_eq!(run(dev.cool(&mut fw, &h, 0)), Err(Invalid::State.into()));
    fw.inject(Injection::Reject);
    assert_eq!(
        run(dev.start(&mut fw, &h)),
        Err(Fault::Bus(Kind::Device).into())
    );
    run(dev.start(&mut fw, &h)).unwrap();
    assert_eq!(fw.band(), Some(2));
    assert_eq!(dev.current(), 2);
    run(dev.cool(&mut fw, &h, 2)).unwrap();
    assert_eq!(fw.firmware.sent.len(), 1);
    run(dev.cool(&mut fw, &h, 0)).unwrap();
    assert_eq!(fw.band(), Some(4));
    assert_eq!(dev.current(), 0);
    run(dev.cool(&mut fw, &h, u32::MAX)).unwrap();
    assert_eq!(dev.current(), 7);
    fw.inject(Injection::Lost);
    assert_eq!(
        run(dev.stop(&mut fw, &h)),
        Err(Fault::Bus(Kind::Timeout).into())
    );
    assert_eq!(dev.state(), State::Changing);
    assert_eq!(fw.band(), Some(4));
    run(dev.restore(&mut fw, &h)).unwrap();
    assert_eq!(fw.band(), Some(7));
    run(dev.stop(&mut fw, &h)).unwrap();
    assert_eq!(dev.state(), State::Stopped);
    assert_eq!(fw.band(), Some(4));
    fw.vanish();
    assert_eq!(run(dev.start(&mut fw, &h)), Err(Error::Gone));
}
#[test]
fn interrupted_ack() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut fw = Model::new(ModelConfig { delay: us(200) });
    let mut dev = Controller::new(Temperature);
    sim.run(dev.start(&mut fw, &sim)).unwrap();
    {
        let mut f = pin!(dev.cool(&mut fw, &sim, 5));
        assert!(
            f.as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(fw.band(), Some(5));
    assert_eq!(dev.current(), 2);
    assert_eq!(
        sim.run(dev.cool(&mut fw, &sim, 2)),
        Err(Invalid::State.into())
    );
    sim.run(dev.restore(&mut fw, &sim)).unwrap();
    assert_eq!(fw.band(), Some(2));
    assert_eq!(dev.state(), State::Running);
}
#[test]
fn retain_floor() {
    let h = NopHal;
    let mut model = Model::new(ModelConfig::default());
    let mut bus = Connection {
        provider: &mut model,
        bus: &mut (),
    };
    let mut dev = Controller::new(Rail::new(&[16, 128, 256]).unwrap());
    run(dev.start(&mut bus, &h)).unwrap();
    run(dev.cool(&mut bus, &h, 0)).unwrap();
    assert_eq!(bus.provider.slots, []);
    assert_eq!(
        run(dev.cool(&mut bus, &h, 3)),
        Err(Invalid::Level(3).into())
    );
    bus.provider.inject(Injection::Lost);
    assert_eq!(
        run(dev.cool(&mut bus, &h, 1)),
        Err(Fault::Bus(Kind::Timeout).into())
    );
    run(dev.restore(&mut bus, &h)).unwrap();
    for state in [2, 0, 0] {
        run(dev.cool(&mut bus, &h, state)).unwrap();
    }
    run(dev.stop(&mut bus, &h)).unwrap();
    assert_eq!(
        model.slots,
        [
            Some(Slot {
                level: 128,
                enabled: true
            }),
            None,
            Some(Slot {
                level: 256,
                enabled: true
            }),
            Some(Slot {
                level: 16,
                enabled: false
            }),
            None
        ]
    );
}
#[test]
fn regulator() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    for floor in [true, false] {
        let mut fw = Firmware::new(SWITCHER);
        let mut rail = Supply::<1>::new(SWITCHER);
        sim.run(rail.start(&mut fw, &sim)).unwrap();
        let mut dev = Controller::new(Rail::new(&[16, 192]).unwrap());
        let key = if floor { Key::FloorLevel } else { Key::Level };
        let mut c = Connection {
            provider: &mut rail.port(0, Scope::Both, floor),
            bus: &mut fw,
        };
        sim.run(dev.start(&mut c, &sim)).unwrap();
        for state in [1, 0] {
            sim.run(dev.cool(&mut c, &sim, state)).unwrap();
            for set in [rpm::Set::Active, rpm::Set::Sleep] {
                assert_eq!(
                    c.bus.value(set, key),
                    Some(if state == 0 { 16 } else { 192 })
                );
                assert_eq!(c.bus.value(set, Key::Enable), Some(state));
            }
        }
        sim.run(dev.stop(&mut c, &sim)).unwrap();
        assert_eq!(fw.value(rpm::Set::Active, key), None);
    }
}
#[test]
fn regulator_failure() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut fw = Firmware::new(SWITCHER);
    let mut rail = Supply::<1>::new(SWITCHER);
    sim.run(rail.start(&mut fw, &sim)).unwrap();
    let mut dev = Controller::new(Rail::new(&[16, 128]).unwrap());
    let mut c = Connection {
        provider: &mut rail.port(0, Scope::Both, true),
        bus: &mut fw,
    };
    sim.run(dev.start(&mut c, &sim)).unwrap();
    sim.run(dev.cool(&mut c, &sim, 1)).unwrap();
    c.bus.backend.fail = Some((c.bus.backend.sent.len(), Kind::Device));
    assert!(sim.run(dev.cool(&mut c, &sim, 0)).is_err());
    assert_eq!(dev.current(), 1);
    sim.run(rail.restore(&mut fw, &sim)).unwrap();
    let mut c = Connection {
        provider: &mut rail.port(0, Scope::Both, true),
        bus: &mut fw,
    };
    sim.run(dev.restore(&mut c, &sim)).unwrap();
    assert_eq!(c.bus.value(rpm::Set::Active, Key::FloorLevel), Some(128));
    sim.run(dev.stop(&mut c, &sim)).unwrap();
}
#[test]
fn futures() {
    let h = NopHal;
    let mut dev = Controller::new(Temperature);
    let mut fw = Model::new(ModelConfig::default());
    {
        let f = dev.start(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = dev.cool(&mut fw, &h, 7);
        hw::testing::assert_send(&f);
        println!("cool {}", size_of_val(&f));
    }
    {
        let f = dev.restore(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = dev.stop(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    let mut rail = Controller::new(Rail::new(&[16, 192]).unwrap());
    let mut bus = Connection {
        provider: &mut fw,
        bus: &mut (),
    };
    {
        let f = rail.cool(&mut bus, &h, 1);
        hw::testing::assert_send(&f);
        println!("rail_cool {}", size_of_val(&f));
    }
    {
        let f = rail.stop(&mut bus, &h);
        hw::testing::assert_send(&f);
        println!("rail_stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn temperature_updates(states in proptest::collection::vec(0..15u32,0..24)){
        let mut dev=Controller::new(Temperature);
        let mut fw=Model::new(ModelConfig::default());
        run(dev.start(&mut fw,&NopHal)).unwrap();
        let mut last=2;
        let mut writes=1;
        for request in states{
            run(dev.cool(&mut fw,&NopHal,request)).unwrap();
            let state=request.min(7);
            writes+=usize::from(state!=last);
            last=state;
            prop_assert_eq!(fw.firmware.sent.len(),writes);
            prop_assert_eq!(dev.current(),state);
            prop_assert_eq!(fw.band(),Some(if state==0{4}else{state}));
        }
    }
    #[test]
    fn rail_levels(levels in proptest::collection::vec(any::<u16>(),0..15),id in 0..16u32){
        let rail=Rail::new(&levels);
        if levels.is_empty()||levels[1..].contains(&0){prop_assert_eq!(rail,Err(Invalid::Table.into()));}
        else{
            let rail=rail.unwrap();
            prop_assert_eq!(rail.maximum() as usize,levels.len()-1);
            prop_assert_eq!(rail.level(id).ok(),levels.get(id as usize).copied());
        }
    }
}
