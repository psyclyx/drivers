//! Claim, open and release a component.
use coresight::Component;
use coresight_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Component::new(s.mmio());
    c.claim(&s).unwrap();
    c.access(&s).unwrap().verify().unwrap();
    c.release(&s).unwrap();
    s.with_device(|m, _| {
        assert!(m.block.locked());
        assert_eq!(m.block.tags(), 0);
    });
    println!("CoreSight claim released");
}
