//! Channel selection and counter scaling.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_ppc::{Counts, governor::load, wire::select};
fn bench(c: &mut Criterion) {
    let counts: [Counts; 8] = core::array::from_fn(|i| Counts {
        ccnt: 20_000,
        pmcnt0: 0,
        pmcnt1: i as u32 * 1000,
    });
    c.bench_function("select", |b| {
        b.iter(|| select(black_box([4, 2, 2]), black_box(&counts)));
    });
    c.bench_function("load", |b| {
        b.iter(|| load(black_box(112_500), black_box(2_000_000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
