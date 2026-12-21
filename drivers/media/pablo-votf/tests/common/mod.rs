//! Synthetic nodes with distinct register layouts.
#![allow(dead_code, reason = "shared fixtures used by independent targets")]
use hw::{Bound, Window, time::us};
use pablo_votf::{
    Config, Controller, Endpoint, Module, Node, Route, Service, Timeouts, regs::APERTURE,
};
use pablo_votf_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimMmio};

pub(crate) type World = Sim<Model>;
pub(crate) type Host = Controller<Window<SimMmio<Model>>, 2>;
pub(crate) const A: u16 = 0x5544;
pub(crate) const B: u16 = 0xbb33;
pub(crate) const ROUTE: Route = Route::new(Endpoint::new(A, 1), Endpoint::new(B, 10));
pub(crate) const BASIC: Service = Service::lines(ROUTE, 24);
pub(crate) fn fast() -> Timeouts {
    Timeouts {
        reset: Bound::new(us(30), us(1)),
        flush: Bound::new(us(50), us(2)),
    }
}
pub(crate) fn cfg() -> Config<2> {
    let mut nodes = [
        Node::new(A, Module::Server2x2),
        Node::new(B, Module::Server16x16),
    ];
    nodes[0].wrapper = true;
    Config {
        nodes,
        timeouts: fast(),
    }
}
pub(crate) fn world_with(cfg: Config<2>) -> World {
    Sim::new(
        Model::new(ModelConfig::new(cfg.nodes.map(|n| n.module))),
        DMA_BASE,
    )
}
pub(crate) fn world() -> World {
    world_with(cfg())
}
pub(crate) fn host(s: &World, cfg: Config<2>) -> Host {
    let windows = core::array::from_fn(|i| Window::new(s.mmio(), i * APERTURE));
    Controller::new(windows, cfg).unwrap()
}
pub(crate) fn bring_up(s: &World) -> Host {
    let mut c = host(s, cfg());
    s.run(c.start(s)).unwrap();
    c
}
