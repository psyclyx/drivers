//! Submit a protection change and read the simulated histogram.
use google_tzprot::{Config, Controller};
use google_tzprot_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut c = Controller::new(Model::default(), Config::LINUX).unwrap();
    s.run(c.protect(&s, 4, true)).unwrap();
    let mut bins = [0; 256];
    s.run(c.histogram(&s, 1, 3, &mut bins)).unwrap();
    assert_eq!(bins[255], 255);
    s.run(c.protect(&s, 4, false)).unwrap();
    let model = c.into_port();
    assert_eq!(model.requests.len(), 3);
    assert!(model.protected.is_empty());
    println!(
        "{} acknowledged commands and {} histogram bins",
        model.requests.len(),
        bins.len()
    );
}
