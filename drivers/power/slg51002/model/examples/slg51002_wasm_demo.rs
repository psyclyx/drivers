//! Program a voltage, confirm regulation, capture an event and shut down.
use hw::{
    Bound,
    time::{ms, us},
};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use slg51002::{Config, Controller, Mode, Rail, Status};
use slg51002_model::{Fault, ModelConfig, PmicModel};

fn main() {
    let address = Addr::new(0x55);
    let target = PmicModel::new(ModelConfig::default());
    let mut bus = SimI2c::new(TargetBus::new().with(address, target));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::new(address, Mode::LdoGpio)).unwrap();
    let rail = Rail::Ldo8;
    s.run(async {
        c.start(&mut bus, &s).await.unwrap();
        c.set_voltage(&mut bus, &s, rail, 930_000, 940_000)
            .await
            .unwrap();
        c.set_enabled(&mut bus, &s, rail, true).await.unwrap();
        let status = c
            .wait_ready(&mut bus, &s, rail, Bound::new(ms(2), us(100)))
            .await
            .unwrap();
        assert_eq!(status, Status::On);
        bus.bus
            .target_mut::<PmicModel>(address)
            .unwrap()
            .inject(Fault::OverCurrent(rail, true));
        assert!(bus.bus.any_irq());
        let e = c.take_irq(&mut bus, &s).await.unwrap();
        assert_eq!(e.over_current, rail.bit());
        c.set_enabled(&mut bus, &s, rail, false).await.unwrap();
        c.stop(&mut bus, &s).await.unwrap();
    });
    println!("slg51002 observed the LDO{} current event", rail.number());
}
