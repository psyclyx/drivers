//! Stream matching and per-page invalidations.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use smmu_v2::{Stream, wire::invalidate_va};
fn bench(c: &mut Criterion) {
    c.bench_function("smmu-v2/match", |b| {
        b.iter(|| black_box(Stream { id: 512, mask: 255 }).overlaps(black_box(Stream::exact(641))));
    });
    c.bench_function("smmu-v2/tlbival", |b| {
        b.iter(|| invalidate_va(black_box(32), black_box(0xDEAD_0000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
