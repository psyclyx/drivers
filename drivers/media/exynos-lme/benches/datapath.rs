//! Temporal surface planning and unpacking one vector row.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_lme::{Job, Vector};
fn bench(c: &mut Criterion) {
    let job = Job::new(1664, 1248);
    c.bench_function("lme_layout", |b| {
        b.iter(|| black_box(black_box(job).layout().unwrap()));
    });
    let row: [[u8; 4]; 208] = core::array::from_fn(|i| [i as u8, 0xff, 0, 1]);
    c.bench_function("lme_unpack_row", |b| {
        b.iter(|| black_box(black_box(row).map(Vector::from_bytes)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
