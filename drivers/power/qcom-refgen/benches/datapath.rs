//! Enable field decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_refgen::{Config, Snapshot};
fn bench(c: &mut Criterion) {
    c.bench_function("enabled", |b| {
        b.iter(|| Snapshot::decode(Config::Split, black_box(7), black_box(0x37)).enabled());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
