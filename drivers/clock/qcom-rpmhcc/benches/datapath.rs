//! Vote computation.
#![allow(missing_docs)]
use clock::Demand;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rpmhcc::{Output, clocks::scale};
fn bench(c: &mut Criterion) {
    c.bench_function("rpmhcc/scale", |b| {
        b.iter(|| scale(Demand::Rate(black_box(500_000_000)), black_box(19_200_000)));
    });
    c.bench_function("rpmhcc/binding", |b| {
        b.iter(|| Output::decode(black_box(28)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
