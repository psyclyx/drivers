//! Exercise calibration, suspend and wake on the WASI host.
use qusb2::{Config, Controller, Inputs, Line, Role, Trim, Write, regs};
use qusb2_model::{Qusb2Model, resources};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(
        Qusb2Model::new(qusb2_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut set = resources(&sim);
    let init = [Write::new(regs::PORT_TUNE1, 0x0a)];
    let mut phy = Controller::new(sim.mmio(), Config::new(&init)).unwrap();
    let inputs = Inputs {
        trim: Trim::from_efuse(0x52, 4, 3),
        ..Inputs::default()
    };
    sim.run(phy.start(&sim, &mut set, Role::Device, inputs))
        .unwrap();
    sim.run(phy.suspend(&sim, &mut set, Line::FullOrHighSpeed))
        .unwrap();
    assert!(sim.irq_asserted());
    sim.run(phy.resume(&sim, &mut set)).unwrap();
    assert!(phy.ready().unwrap());
    sim.run(phy.stop(&sim, &mut set)).unwrap();
    println!(
        "QUSB2 calibrated, woke and released all votes in {:?}",
        sim.now()
    );
}
