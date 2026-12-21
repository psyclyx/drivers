//! Notify a reader about a frame and observe credit-based drain.
use hw::{Window, time::us};
use pablo_votf::{
    Config, Controller, Endpoint, Module, Node, Rate, Route, Service, regs::APERTURE,
};
use pablo_votf_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};

fn main() {
    let nodes = [
        Node::new(11, Module::Server3x1),
        Node::new(12, Module::Server0x4),
    ];
    let s = Sim::new(
        Model::new(ModelConfig::new(nodes.map(|n| n.module))),
        DMA_BASE,
    );
    let mut ring = Controller::new(
        [Window::new(s.mmio(), 0), Window::new(s.mmio(), APERTURE)],
        Config::new(nodes),
    )
    .unwrap();
    s.run(ring.start(&s)).unwrap();
    let route = Route::new(Endpoint::new(11, 2), Endpoint::new(12, 3));
    let mut link = Service::lines(route, 48);
    link.writer = Some(Rate::lines(1, 5));
    ring.connect(&s, link).unwrap();
    s.with_device(|m, cx| m.transmit(cx, route.source, 48).unwrap());
    assert_eq!(
        ring.status(&s, route).unwrap().writer.unwrap().fullness,
        Some(5)
    );
    s.advance(us(100));
    let done = s.with_device(|m, _| m.done()[0]);
    assert_eq!(done.route, route);
    assert_eq!(done.received, 48);
    println!(
        "VOTF delivered {} lines using {} credits",
        done.received, done.peak
    );
    s.run(ring.stop(&s)).unwrap();
}
