//! Negotiate NCI 2.0, activate a synthetic RF link and submit
//! three packets with one outstanding credit.
use i2c_model::{SimI2c, TargetBus};
use nci::{Command, op};
use st21nfc::{ADDRESS, Config, Controller, Port};
use st21nfc_model::{ModelConfig, St21};
fn main() {
    let mut bus = SimI2c::new(TargetBus::new().with(ADDRESS, St21::new(ModelConfig::default())));
    let mut c = Controller::new(Config::new(ADDRESS));
    let sim = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut scratch = [0; 258];
    let info = sim
        .run(c.start(&mut bus, &sim, &mut scratch, |_| {}))
        .unwrap();
    assert_eq!(info.version, 0x20);
    let mut notes = [0; 64];
    let mut session = c.session(&mut notes).unwrap();
    let mut reply = [0; 16];
    let discover = Command::new(op::DISCOVER, &[1, 0, 1]).unwrap();
    let rsp = sim
        .run(session.command(
            &mut Port::new(&mut bus, &sim, &mut scratch),
            discover,
            &mut reply,
            |_| {},
        ))
        .unwrap();
    assert_eq!(rsp.status, 0);
    bus.bus
        .target_mut::<St21>(ADDRESS)
        .unwrap()
        .activate(8, 2, 1, true);
    let mut io = Port::new(&mut bus, &sim, &mut scratch);
    assert!(sim.run(session.pump(&mut io, |_| {})).unwrap());
    let mut grants = 0;
    sim.run(session.transmit(&mut io, 0, &[1, 2, 3, 4, 5], |_| grants += 1))
        .unwrap();
    assert_eq!(grants, 2);
    println!(
        "NCI 2.0 RF interface {} sent {} bytes",
        session.active().unwrap().interface,
        session.submitted()
    );
}
