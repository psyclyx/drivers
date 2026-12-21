//! Query a simulated revision and complete a supplied reset program.
use cp_pmic::{Config, Controller, Step};
use cp_pmic_model::{Model, ModelConfig};
use hw::time::us;
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = TargetBus::default();
    let mc = ModelConfig {
        otp: 0x4ac,
        version: 4,
    };
    Model::attach(&mut b, 7, mc).unwrap();
    let steps = [Step {
        register: 0x677,
        value: 3,
        delay: us(120),
    }];
    let mut c = Controller::new(Config::new(7, mc.otp, &steps)).unwrap();
    let version = s.run(c.otp_version(&mut b, &s)).unwrap();
    s.run(c.warm_reset(&mut b, &s)).unwrap();
    println!("Version {version}, {} SPMI accesses", b.log.len());
}
