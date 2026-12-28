//! Host session, suspend and debugger hand-over on the WASI host.
use m31_eusb2::{Config, Controller, Reference, Role, State};
use m31_eusb2_model::{M31Model, ModelConfig, resources};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(M31Model::new(ModelConfig::default()), DMA_BASE);
    sim.with_device(|m, _| m.enable_debugger(true));
    let mut set = resources(&sim);
    let cfg = Config::new(Reference::from_hz(19_200_000).unwrap());
    let mut phy = Controller::new(sim.mmio(), cfg).unwrap();
    sim.run(phy.start(&sim, &mut set, Role::Host, true))
        .unwrap();
    assert!(sim.with_device(|m, _| m.operational()));
    sim.run(phy.suspend(&sim, &mut set)).unwrap();
    sim.run(phy.resume(&sim, &mut set)).unwrap();
    sim.run(phy.disconnect(&sim, &mut set, false)).unwrap();
    assert_eq!(phy.state(), State::Debugger);
    assert!(sim.with_device(|m, _| m.debugger_alive() && m.violations().is_empty()));
    println!("eUSB2 host session done, debugger back at {:?}", sim.now());
}
