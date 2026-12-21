//! One firmware registration result and loader status.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_seclog::Report;
fn bench(c: &mut Criterion) {
    c.bench_function("seclog/loader", |b| {
        b.iter(|| {
            Report::parse(black_box(0xa001_ef12))
                .unwrap()
                .loader(black_box(3))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
