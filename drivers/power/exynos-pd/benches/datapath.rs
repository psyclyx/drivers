//! Power state and CPU slot decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_pd::{Cpu, Domain};
fn bench(c: &mut Criterion) {
    c.bench_function("PD identity", |b| {
        b.iter(|| Domain::from_cal_id(black_box(0xb138_0014)));
    });
    c.bench_function("CPU inform", |b| {
        b.iter(|| Cpu::new(black_box(7), black_box(7)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
