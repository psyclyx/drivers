//! Drive a serial clock through a mux and divider.
use exynos_cmu::{Cmu, Config, Controller, Demand, Provider, id::VDOUT_CLK_PERIC0_USI1_USI as USI};
use exynos_cmu_model::{Model, banks};
use sim::{DMA_BASE, Sim};
fn main() {
    let mut d = Model::default();
    d.set(Cmu::Top, hw::Reg::new(0x10ec), 1);
    let h = Sim::new(d, DMA_BASE);
    let windows = banks(&h, [Cmu::Top, Cmu::Peric0]);
    let mut c = Controller::new(&windows, Config::LINUX).unwrap();
    c.start(&h).unwrap();
    for rate in [12_000_000, 100_000_000] {
        h.run(c.request(&mut (), &h, USI, Demand::Rate(rate)))
            .unwrap();
        println!("{} {} Hz", USI.name(), c.rate(USI).unwrap());
    }
    h.run(c.request(&mut (), &h, USI, Demand::Off)).unwrap();
    c.stop(&h).unwrap();
}
