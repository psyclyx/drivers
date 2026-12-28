//! Identify an SN220, start NCI and cold reset its secure element.
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use sn_nci::{ADDRESS, Config, Controller, Io, Origin, Pins};
use sn_nci_model::{ModelConfig, Pad, Sn};

fn main() {
    let chip = Sn::new(ModelConfig::SN220);
    let mut bus = SimI2c::new(TargetBus::new().with(ADDRESS, chip.clone()));
    let mut pads = chip.pads();
    let line = |pin| gpio::Line {
        pin,
        active_low: false,
    };
    let mut c = Controller::new(Config::new(Pins {
        enable: line(Pad::Enable),
        irq: line(Pad::Irq),
        download: None,
    }));
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut scratch = [0; 258];
    let mut io = Io {
        bus: &mut bus,
        gpio: &mut pads,
        hal: &sim,
        scratch: &mut scratch,
    };
    sim.run(c.power_on(&mut io)).unwrap();
    let id = sim.run(c.identify(&mut io)).unwrap();
    let info = sim.run(c.start(&mut io)).unwrap();
    sim.run(c.element_on(&mut io)).unwrap();
    sim.run(c.element_reset(&mut io, Origin::Element, |_| {}))
        .unwrap();
    sim.run(c.power_off(&mut io)).unwrap();
    assert!(chip.state().enabled());
    sim.run(c.element_off(&mut io)).unwrap();
    let state = chip.state();
    println!(
        "{:?} {:?}, NCI {:#x}, {} element reset, VEN {}",
        id.chip,
        id.firmware,
        info.version,
        state.element_resets,
        state.enabled()
    );
}
