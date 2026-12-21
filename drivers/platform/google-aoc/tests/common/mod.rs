//! AoC fixtures.
#![allow(dead_code)]
use google_aoc::{Config, Controller, Kind, Timeouts};
use google_aoc_model::{Layout, Model, duplex};
use hw::{Bound, time::ms};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
pub(crate) type Aoc = Controller<SimMmio<Model>, SimDma<Model>>;
pub(crate) const IPC: usize = 256;
pub(crate) const fn fast() -> Config {
    let bound = Bound::new(ms(5), ms(1));
    Config {
        timeouts: Timeouts {
            power: bound,
            manager: bound,
            boot: bound,
        },
    }
}
pub(crate) fn world() -> (Sim<Model>, Aoc) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let c = Controller::new(s.mmio(), s.alloc(4096, 4096), fast()).unwrap();
    (s, c)
}
pub(crate) fn layout() -> Layout {
    let mut control = duplex("control", Kind::Queue, 24, 2);
    control.irq = 28;
    let mut ring = duplex("stream", Kind::Ring, 13, 1);
    ring.push = true;
    let mut b = duplex("buffer", Kind::Buffer, 8, 2);
    b.down = (0, 0);
    Layout::new(&[control, ring, b])
}
pub(crate) fn update<R>(s: &Sim<Model>, f: impl FnOnce(&mut [u8]) -> R) -> R {
    s.with_bus(|b| f(&mut b.region_mut(DMA_BASE)[IPC..]))
}
pub(crate) fn running(layout: &Layout) -> (Sim<Model>, Aoc) {
    let (s, mut c) = world();
    update(&s, |b| layout.publish(b));
    c.handoff(&s, IPC).unwrap();
    (s, c)
}
