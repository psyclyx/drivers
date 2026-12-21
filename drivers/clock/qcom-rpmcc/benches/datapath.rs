//! Physical rate votes.
#![allow(missing_docs)]
use clock::Demand;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rpmcc::{Clock, Output};
fn bench(c: &mut Criterion) {
    c.bench_function("rpmcc/votes", |b| {
        b.iter(|| {
            Clock::Bimc.votes(
                Demand::Rate(black_box(500_000_000)),
                Demand::Rate(black_box(360_000_000)),
            )
        });
    });
    c.bench_function("rpmcc/binding", |b| {
        b.iter(|| Output::decode(black_box(97)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
