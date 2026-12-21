//! Combined DP link training and USB suspend on WASI.
use qmp_usbdp::{Config, Controller, Level, Mode, Orientation, Rate, Route, Wake};
use qmp_usbdp_model::{ModelConfig, QmpModel, resources};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(QmpModel::new(ModelConfig::default()), DMA_BASE);
    let mut set = resources(&sim);
    let mut phy = Controller::new(sim.mmio(), Config::V3).unwrap();
    let route = Route {
        mode: Mode::UsbDp,
        orientation: Orientation::Normal,
    };
    sim.run(phy.start(&sim, &mut set, route)).unwrap();
    let link = sim
        .run(phy.start_dp(&sim, &mut set, Rate::Hbr2, &[Level::default(); 2]))
        .unwrap();
    sim.run(phy.suspend(&sim, &mut set, Wake::SuperSpeed))
        .unwrap();
    let drive = phy.train(&[Level { swing: 1, pre: 1 }; 2]).unwrap();
    sim.with_device(|m, _| m.wake(true));
    assert_ne!(sim.run(phy.resume(&sim, &mut set)).unwrap().0, 0);
    sim.run(phy.stop(&sim, &mut set)).unwrap();
    sim.with_device(|m, _| assert_eq!(m.violations(), 0));
    println!("{link:?} {drive:?}, USB resumed and resources released");
}
