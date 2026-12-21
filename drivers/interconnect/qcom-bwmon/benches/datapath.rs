//! Zone and throughput extraction.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_bwmon::window::{highest, peak};
fn bench(c: &mut Criterion) {
    c.bench_function("bwmon/zone", |b| {
        b.iter(|| highest(black_box(0), black_box(0x1_ff02)));
    });
    c.bench_function("bwmon/peak", |b| {
        b.iter(|| peak(black_box(1003), black_box(65_536)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
