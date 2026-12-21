//! Small link fixtures.
#![allow(dead_code)]
use dsi_model::LINK;
use exynos_dsim::{Clock, Config, Controller, Instance, Mode, Timeouts};
use exynos_dsim_model::{Host, bind};
use hw::{Bound, Window, time::us};
use sim::{DMA_BASE, Sim, SimMmio};
pub(crate) fn config() -> Config {
    let clock = Clock::calculate(24_576_000, 1368, 20).unwrap();
    let short = Bound::new(us(50), us(10));
    let timeouts = Timeouts {
        write: short,
        read: short,
        idle: short,
        phy: short,
        ..Timeouts::LINUX
    };
    Config {
        timeouts,
        ..Config::new(Instance::Primary, Mode::new(LINK), clock)
    }
}
pub(crate) fn host(cfg: Config) -> (Sim<Host>, Controller<Window<SimMmio<Host>>>) {
    let sim = Sim::new(Host::default(), DMA_BASE);
    let mut c = bind(sim.mmio(), cfg).unwrap();
    sim.run(c.configure(&sim)).unwrap();
    sim.run(c.start(&sim)).unwrap();
    (sim, c)
}
