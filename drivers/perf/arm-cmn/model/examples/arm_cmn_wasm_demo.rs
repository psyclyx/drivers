//! Read cache misses across two home nodes.
use arm_cmn::{Controller, Event, Kind, Selector};
use arm_cmn_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let cfg = ModelConfig::default();
    let mapping = cfg.mapping();
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::<_, 12, 4, 2>::new(s.mmio(), mapping);
    let caps = c.start(&s).unwrap();
    let ids = c
        .reserve_group([Event::Cycles(None), Event::all(Kind::Hnf, 1)])
        .unwrap();
    s.advance(hw::time::ms(500));
    let miss = Selector {
        kind: Kind::Hnf,
        event: 1,
        occupancy: 0,
    };
    s.with_device(|model, _| {
        model.signal(0, 0, miss, 80_000);
        model.signal(1, 0, miss, 70_000);
    });
    let [cycles, misses] = c.snapshot(ids).unwrap();
    assert_eq!((cycles, misses), (500_000, 150_000));
    println!(
        "{} crosspoints, {cycles} cycles, {misses} cache misses",
        caps.crosspoints
    );
    c.stop(&s).unwrap();
}
