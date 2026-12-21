//! Address translation and inclusive VM range encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use sysmmu_v9::wire::{LARGE, address, invalidate};
fn bench(c: &mut Criterion) {
    c.bench_function("sysmmu-v9/leaf", |b| {
        b.iter(|| address(black_box(0x1234_500d), LARGE, black_box(0x2100)));
    });
    c.bench_function("sysmmu-v9/range", |b| {
        b.iter(|| invalidate(black_box(0x9000_0000), black_box(0x9fff_ffff)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
