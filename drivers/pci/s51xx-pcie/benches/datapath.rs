//! Posted notification encoding and conventional MSI dispatch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use s51xx_pcie::{Controller, wire};
use s51xx_pcie_model::{Function, Model, ModelConfig};
use sim::Sim;

fn bench(c: &mut Criterion) {
    let s = Sim::new(Model::default(), sim::DMA_BASE);
    let f = Function(s.clone());
    let mut d = Controller::new(s.mmio(), ModelConfig::default().driver()).unwrap();
    s.run(d.start(&s, &f)).unwrap();
    let handle = d.irq_handle().unwrap();
    let msg = handle.message(0).unwrap();
    c.bench_function("encode", |b| b.iter(|| wire::encode(black_box(73))));
    c.bench_function("dispatch", |b| {
        b.iter(|| d.on_irq(handle.take_irq(black_box(msg)).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
