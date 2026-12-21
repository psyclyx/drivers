//! Hardware clock selection.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_lpg::Clock;
fn bench(c: &mut Criterion) {
    c.bench_function("lpg/clock", |b| {
        b.iter(|| Clock::nearest(black_box(1_085_700)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
