//! Correct, configure and read the converter.
use hl7603::{Config, Controller, CurrentLimit, Output, Path, Switching};
use hl7603_model::{Fault, Model, ModelConfig};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let address = Addr::new(0x75);
    let mut b = SimI2c::new(TargetBus::new().with(address, Model::new(ModelConfig::default())));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config {
        address,
        output: Output::exact(3400).unwrap(),
        ceiling: Output::exact(3600).unwrap(),
        current: CurrentLimit::exact(5000).unwrap(),
        switching: Switching::AutoPfm,
    })
    .unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(s.run(c.status(&mut b, &s)), Ok(Path::Bypass));
    let model = b.bus.target_mut::<Model>(address).unwrap();
    model.inject(Fault::Status(0x12));
    assert_eq!(s.run(c.status(&mut b, &s)), Ok(Path::Fault(0x12)));
    println!("hl7603 configured, fault reported");
}
