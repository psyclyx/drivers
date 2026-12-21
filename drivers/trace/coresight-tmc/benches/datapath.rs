//! Scatter/gather descriptor and snapshot bounds.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_tmc::wire::{self, Entry};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    c.bench_function("tmc/descriptor", |b| {
        b.iter(|| wire::entry(black_box(0x2a_fedc_7000), Entry::Normal).unwrap());
    });
    c.bench_function("tmc/captured", |b| {
        b.iter(|| {
            wire::captured(
                black_box(4 << 20),
                black_box(0x10000),
                black_box(0x4000),
                false,
            )
            .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
