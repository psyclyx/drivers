//! Cold startup and touch wake.
use qcom_lcdb::{Config, Controller, Outputs};
use qcom_lcdb_model::{CONFIG, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(Config {
        ramp: true,
        ..CONFIG
    })
    .unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.set_outputs(
        &mut b,
        &s,
        Outputs {
            ldo: 5_550_000,
            ncp: 5_600_000,
        },
    ))
    .unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
    s.run(c.touch_wake(&mut b, &s)).unwrap();
    s.run(c.enable(&mut b, &s)).unwrap();
    println!("after wake {:?}", s.run(c.voltages(&mut b, &s)).unwrap());
    s.run(c.stop(&mut b, &s)).unwrap();
}
