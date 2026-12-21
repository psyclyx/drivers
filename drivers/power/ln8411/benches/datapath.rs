//! LN8411 register conversions and control loop.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ln8411::{Adc, Sample, direct::Loop};
use ln8411_model::{TARGET, USB};
fn bench(c: &mut Criterion) {
    let raw = [
        0x05, 0, 0x05, 0x50, 0, 0, 0, 0, 0, 0, 0x0c, 0x80, 0, 0, 0, 0, 0, 0,
    ];
    c.bench_function("ln8411/adc", |b| {
        b.iter(|| Sample::decode(black_box(&raw), Adc::default()));
    });
    let sample = Sample::decode(&raw, Adc::default());
    let control = Loop::new(USB, TARGET, sample.vbat_uv).unwrap();
    c.bench_function("ln8411/control", |b| {
        b.iter(|| {
            let mut l = black_box(control);
            l.advance(black_box(sample))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
