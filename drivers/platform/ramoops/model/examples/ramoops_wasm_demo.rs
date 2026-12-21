//! Retain a console page across boot boundaries.
use ramoops::{Config, Controller};
use ramoops_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let cfg = Config {
        offset: 0,
        mapped: 128,
        bytes: 128,
        salt: 0,
    };
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut console = Controller::new(s.mmio(), cfg).unwrap();
    console.clear(&s).unwrap();
    console.append(&s, b"console from last boot").unwrap();
    console.stop(&s);
    let data = s.with_device(|m, _| m.image().to_vec());
    let next = Sim::new(Model::retained(data), DMA_BASE);
    let mut log = Controller::new(next.mmio(), cfg).unwrap();
    log.start(&next).unwrap();
    let mut buf = [0u8; 64];
    let used = log.read(0, &mut buf).unwrap();
    assert_eq!(&buf[..used], b"console from last boot");
    println!("Recovered {used} console bytes");
}
