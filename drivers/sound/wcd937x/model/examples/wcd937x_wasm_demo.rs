//! Attach a simulated headset, sample the microphone and measure its load.
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Id, Number};
use soundwire_model::{Model as Link, ModelConfig as LinkConfig};
use wcd937x::{Config, Controller, Headset, Jack, Links, Load, Mux};
use wcd937x_model::{Model, ModelConfig};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let links = Links {
        tx: Number::new(2).unwrap(),
        rx: Number::new(4).unwrap(),
    };
    let mut codec = Controller::new(Config::new([1650, 1800, 2200])).unwrap();
    let mut tx = Link::new(LinkConfig::default());
    let mut die = Model::new(ModelConfig::default());
    die.adc[Mux::In2 as usize] = 64;
    die.ramps.extend([0x8500; 3]);
    tx.attach(die.peripheral(links.tx, Id::from_raw(0x320d_2340_1802).unwrap()));
    s.run(codec.start(&mut tx, &s, links)).unwrap();
    let cfg = Headset::mechanical(true, true, [25, 50, 75, 100, 200, 300, 400, 500]);
    s.run(codec.arm_headset(&mut tx, &s, cfg)).unwrap();
    tx.devices.get_mut(&links.tx).unwrap().target.plug(true);
    let events = s.run(codec.interrupts(&mut tx, &s)).unwrap();
    s.run(codec.service_jack_irq(&mut tx, &s, events)).unwrap();
    assert_eq!(codec.jack(), Jack::Headset);
    let mv = s.run(codec.sample(&mut tx, &s, Mux::In2)).unwrap();
    let z = s.run(codec.impedance(&mut tx, &s)).unwrap();
    assert_eq!(mv, 800);
    assert_eq!(z.load, Load::Stereo);
    assert_eq!(z.left, Some(64));
    println!("Headset microphone {mv} mV, {z:?}");
    s.run(codec.disarm_headset(&mut tx, &s)).unwrap();
    s.run(codec.stop(&mut tx, &s)).unwrap();
}
