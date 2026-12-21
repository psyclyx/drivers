//! Single GPIO sample and mux lookup.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gpio::Gpio;
use hw::testing::ZeroMmio;
use qcom_tlmm::{Controller, Pin};
fn bench(c: &mut Criterion) {
    let pin = Pin::new(22).unwrap();
    let ctrl = Controller::new(ZeroMmio);
    c.bench_function("tlmm_input", |b| {
        b.iter(|| black_box(&ctrl).get(black_box(pin)));
    });
    c.bench_function("tlmm_mux", |b| {
        b.iter(|| black_box(pin).mux(black_box("gcc_gp3")));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
