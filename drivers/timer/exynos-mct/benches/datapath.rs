//! Compute clock event cycles from a nanosecond deadline.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_mct::Rate;
fn bench(c: &mut Criterion) {
    let rate = Rate::new(24_000_000, 32768, 3).unwrap();
    c.bench_function("MCT event cycles", |b| {
        b.iter(|| rate.cycles(black_box(16_666_667)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
