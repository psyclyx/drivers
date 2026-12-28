//! Play music, switch to the receiver and power down.
use tfa98xx::{Container, Controller};
use tfa98xx_model::{CONFIG, ModelConfig, Outputs, RESET, builder, target};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let bus = i2c_model::TargetBus::new().with(CONFIG.addr, target(ModelConfig::TFA9865));
    let mut b = i2c_model::SimI2c::new(bus);
    let file = builder::example();
    let tuning = Container::parse(&file).unwrap();
    let device = tuning.device(CONFIG.addr).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.reset(&mut Outputs::default(), &s, RESET)).unwrap();
    let found = s.run(c.probe(&mut b, &s)).unwrap();
    let music = device.find(b"music", 48_000).unwrap();
    s.run(c.start(&mut b, &s, &device, music)).unwrap();
    let mut messages = 0;
    device.messages(&device.profile(music).unwrap(), 0, |_| messages += 1);
    let receiver = device.find(b"receiver", 48_000).unwrap();
    s.run(c.select(&mut b, &s, &device, receiver, 0)).unwrap();
    assert!(s.run(c.status(&mut b, &s)).unwrap().amplifier);
    s.run(c.stop(&mut b, &s)).unwrap();
    println!(
        "{:?} {:#x} played music and receiver, {messages} DSP messages",
        found.variant, found.revision
    );
}
