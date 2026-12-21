//! Program and verify a speaker profile, lower boost and shut down.
use sia8109::{Boost, Controller, Mode, Scene};
use sia8109_model::{CONFIG, Outputs, SHARED, target};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = i2c_model::SimI2c::new(i2c_model::TargetBus::new().with(CONFIG.addr, target()));
    let mut g = Outputs::default();
    let mut c = Controller::new(CONFIG).unwrap();
    s.run(c.start(
        &mut g,
        &mut b,
        &s,
        SHARED,
        Mode::new(3).unwrap(),
        Scene::Voice,
    ))
    .unwrap();
    s.run(c.set_boost(&mut b, &s, Boost::V7)).unwrap();
    assert_eq!(s.run(c.boost(&mut b, &s)).unwrap(), Boost::V7);
    s.run(c.stop(&mut g, &s, SHARED)).unwrap();
    assert!(!g.levels[0]);
    println!("SIA8109 voice profile verified and power disabled");
}
