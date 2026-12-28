//! Voltage and refill calculations.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_hv_haptics::wire::{Drive, refill};
fn bench(c: &mut Criterion) {
    c.bench_function("drive", |b| {
        b.iter(|| Drive::new(black_box(9000), black_box(12)));
    });
    c.bench_function("refill", |b| {
        b.iter(|| refill(black_box(20_000), black_box(7711)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
