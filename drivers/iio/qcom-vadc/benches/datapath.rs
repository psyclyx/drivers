//! Sensor code scaling.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_vadc::scale::{die7, resistance};
fn bench(c: &mut Criterion) {
    c.bench_function("adc7_temperature", |b| {
        b.iter(|| die7(black_box(640_000)));
    });
    c.bench_function("adc7_resistance", |b| {
        b.iter(|| resistance(black_box(8192), 100_000));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
