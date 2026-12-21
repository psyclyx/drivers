//! Re-enable a reference buffer, sample mode, then shut down.
use hw::time::us;
use s5910::{Config, Controller, Step, regs::DCXO_LPM};
use s5910_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = TargetBus::default();
    Model::attach(
        &mut bus,
        7,
        ModelConfig {
            mode: 0x40,
            identification: 3,
        },
    )
    .unwrap();
    let on = [Step {
        delay: us(25),
        register: DCXO_LPM,
        value: 0x11,
    }];
    let off = [Step {
        delay: us(50),
        register: DCXO_LPM,
        value: 0x40,
    }];
    let mut c = Controller::new(Config::new(7, &on, &off)).unwrap();
    let mode = s.run(c.restart(&mut bus, &s)).unwrap();
    assert_eq!(mode.after, 0x11);
    println!("DCXO mode {mode:?}");
    s.run(c.shutdown(&mut bus, &s)).unwrap();
    assert_eq!(s.run(c.low_power_mode(&mut bus, &s)), Ok(0x40));
}
