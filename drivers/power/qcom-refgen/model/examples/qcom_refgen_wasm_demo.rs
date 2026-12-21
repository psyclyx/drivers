//! Acquire and release the reference supply.
use qcom_refgen::{Config, Controller};
use qcom_refgen_model::Model;
fn main() {
    let s = sim::Sim::new(Model::default(), sim::DMA_BASE);
    let mut ctrl = Controller::new(s.mmio(), Config::Split);
    let boot = ctrl.start(&s).unwrap();
    ctrl.set_enabled(&s, true).unwrap();
    assert!(ctrl.status().unwrap().enabled());
    ctrl.stop(&s).unwrap();
    assert_eq!(ctrl.status().unwrap(), boot);
    println!("Restored {boot:?}");
}
