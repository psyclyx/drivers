//! Configure both banks and restore them after power loss.
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use rt6160::{Config, Controller, Mode, Ramp, Settings, Voltage};
use rt6160_model::{ModelConfig, RegulatorModel};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let addr = Addr::new(0x37);
    let mut b =
        SimI2c::new(TargetBus::new().with(addr, RegulatorModel::new(ModelConfig::default())));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::new(addr, true)).unwrap();
    let settings = Settings {
        active: Voltage::exact(3_300_000).unwrap(),
        suspend: Voltage::exact(2_500_000).unwrap(),
        mode: Mode::ForcedPwm,
        ramp: Ramp::Mv5,
    };
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.apply(&mut b, &s, settings)).unwrap();
    c.stop(&s);
    let model = b.bus.target_mut::<RegulatorModel>(addr).unwrap();
    model.power(false, s.now());
    model.power(true, s.now());
    s.run(c.start(&mut b, &s)).unwrap();
    let model = b.bus.target::<RegulatorModel>(addr).unwrap();
    assert_eq!(model.raw()[4], settings.active.code());
    assert_eq!(model.raw()[5], settings.suspend.code());
    c.stop(&s);
    println!("rt6160 restored active and suspend selectors");
}
