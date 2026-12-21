//! A stream crosses a funnel and a replicator with two listeners.
use coresight_link::{Config, Controller, Funnel};
use coresight_link_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let funnel = Sim::new(Model::new(ModelConfig::funnel()), DMA_BASE);
    let split = Sim::new(Model::new(ModelConfig::replicator()), DMA_BASE);
    let mut a = Controller::new(funnel.mmio(), Config::Funnel(Funnel::linux(0xff))).unwrap();
    let mut b = Controller::new(split.mmio(), Config::Replicator).unwrap();
    b.start(&split).unwrap();
    a.start(&funnel).unwrap();
    b.acquire(&split, 0).unwrap();
    b.acquire(&split, 1).unwrap();
    a.acquire(&funnel, 5).unwrap();
    assert_eq!(funnel.with_device(|m, _| m.outputs(5)), 1);
    assert_eq!(split.with_device(|m, _| m.outputs(0)), 3);
    a.stop(&funnel).unwrap();
    b.stop(&split).unwrap();
    println!("Two ATB outputs enabled and closed");
}
