//! Program, read back, then stop a simulated parallel charger.
use bq25600::{Controller, Phase};
use bq25600_model::{CONFIG, Charger};
use i2c_model::{SimI2c, TargetBus};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = SimI2c::new(TargetBus::new().with(CONFIG.addr, Charger::default()));
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert_eq!(status.phase, Phase::Fast);
    s.run(c.stop(&mut b, &s)).unwrap();
    println!("Phase {:?}", status.phase);
}
