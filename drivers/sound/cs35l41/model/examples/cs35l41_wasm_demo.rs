//! Start the SPI amplifier, apply synthetic tuning, play and hibernate.
use cirrus_dsp::{Algorithm, Coefficients, Firmware, Space};
use cirrus_dsp_model::image::{Image, ROOT, Tuning};
use cs35l41::{Config, Controller, Output, SpiPort};
use cs35l41_model::{BOOST, CLIENT, LEVEL, STREAM, target};
use spi_model::{SimSpi, TargetBus};
fn main() {
    let mut adapter = SimSpi::new(TargetBus::default().with(CLIENT.cs, target()));
    let mut port = SpiPort::new(&mut adapter, CLIENT, 32).unwrap();
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut ctrl = Controller::new(Config::new(BOOST)).unwrap();
    let detected = s.run(ctrl.start(&mut port, &s)).unwrap();
    s.run(ctrl.configure(&mut port, &s, STREAM)).unwrap();
    let image = Image::new(ROOT, &[]).bytes();
    let mut coefficients = Tuning::new(ROOT.version);
    coefficients.add(ROOT, Space::X, 0, &1234u32.to_be_bytes());
    let tuning = coefficients.bytes();
    let mut storage = [Algorithm::EMPTY; 1];
    s.run(ctrl.boot_dsp(
        &mut port,
        &s,
        Firmware::parse(&image).unwrap(),
        &[Coefficients::parse(&tuning).unwrap()],
        &mut storage,
    ))
    .unwrap();
    s.run(ctrl.play(&mut port, &s, Output::Protected, LEVEL))
        .unwrap();
    s.run(ctrl.stop(&mut port, &s)).unwrap();
    s.run(ctrl.hibernate(&mut port, &s)).unwrap();
    s.run(ctrl.wake(&mut port, &s)).unwrap();
    s.run(ctrl.shutdown(&mut port, &s)).unwrap();
    println!("CS35L41 {detected:?} playback and power cycle complete");
}
