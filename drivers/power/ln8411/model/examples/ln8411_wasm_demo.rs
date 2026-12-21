//! Run a complete synthetic wired charge cycle.
use i2c_model::SimI2c;
use ln8411::{Controller, State};
use ln8411_model::{CONFIG, Pump, TARGET, USB};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = SimI2c::new(Pump::new(ln8411_model::ModelConfig::default()).bus());
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(async {
        c.start(&mut b, &s).await.unwrap();
        let request = c.prepare(&mut b, &s, USB, TARGET).await.unwrap();
        c.enable(&mut b, &s, request).await.unwrap();
        let step = c.tick(&mut b, &s, request).await.unwrap();
        println!("{:?} at {} uV", step.phase, step.request.uv);
        c.stop(&mut b, &s).await.unwrap();
        assert_eq!(c.state(), State::Stopped);
    });
}
