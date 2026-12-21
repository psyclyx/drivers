//! Performance table lookups and wrap extension.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_epss::{Config, Controller, ctrl::extend_cycles};
use qcom_epss_model::{INPUTS, Model};
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut ctrl = Controller::new(s.mmio(), Config::holi(INPUTS, 6));
    ctrl.start(&s).unwrap();
    let t = ctrl.table().unwrap();
    c.bench_function("epss/select", |b| {
        b.iter(|| black_box(t).select(black_box(900_000_000), false));
    });
    c.bench_function("epss/cycles", |b| {
        b.iter(|| extend_cycles(black_box(0xffff_ff10), black_box(50)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
