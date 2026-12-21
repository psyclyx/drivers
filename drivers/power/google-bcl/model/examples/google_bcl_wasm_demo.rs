//! Power a dual-ratio bank and throttle two domains together.
use google_bcl::{Config, Controller, Governor, Timeouts, Zone};
use google_bcl_model::{Model, PROFILE};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let pmu = syscon::Direct::new(hw::testing::ZeroMmio, 0x4000);
    let mut c = Controller::new(s.mmio(), google_bcl::Domain::Tpu, PROFILE).unwrap();
    assert!(c.start(&pmu, &s).unwrap());
    let mut cfg = Config::new([2u8, 3], Timeouts::LINUX);
    cfg.warnings[Zone::Oilo1.index()] = [
        clock::Ceiling::Rate(400_000_000),
        clock::Ceiling::Rate(700_000_000),
    ];
    let mut g = Governor::new(&cfg).unwrap();
    g.assert(s.now(), Zone::Oilo1.mask()).unwrap();
    println!("limits {:?}", g.desired());
    assert!(c.stop(&pmu, &s).unwrap());
}
