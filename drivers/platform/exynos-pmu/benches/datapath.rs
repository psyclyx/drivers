//! PMU wake and firmware request packing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_pmu::{Gate, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("pmu_wake", |b| {
        b.iter(|| wire::wake(black_box(23)));
    });
    c.bench_function("pmu_request", |b| {
        b.iter(|| black_box(Gate::Nfc).request(black_box(true)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
