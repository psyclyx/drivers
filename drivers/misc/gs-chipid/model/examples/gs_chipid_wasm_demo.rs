//! Read product metadata without serial data.
use gs_chipid::{Config, Controller};
use gs_chipid_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let c = Controller::new(h.mmio(), Config::FULL).unwrap();
    let info = c.identify().unwrap();
    println!(
        "{:?} rev {}.{} DVFS {}",
        info.product, info.major, info.minor, info.dvfs
    );
}
