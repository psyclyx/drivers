//! Frequency of a pair of readings.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::Instant;
use qcom_gclk::Sample;
fn bench(c: &mut Criterion) {
    let sample = |cycles, ns| Sample {
        cycles,
        at: Instant::from_nanos(ns),
    };
    let (old, new) = (sample(5, 7), sample(14_000_000, 4_000_000));
    c.bench_function("gclk/khz", |b| {
        b.iter(|| black_box(&new).khz_since(black_box(&old)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
