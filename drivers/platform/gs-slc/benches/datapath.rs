//! Pack a request and decode resize events.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_slc::wire;
use gs_slc_model::CONFIG;
fn bench(c: &mut Criterion) {
    c.bench_function("gs-slc/request", |b| {
        b.iter(|| CONFIG.resize(black_box(47), black_box(true)));
    });
    c.bench_function("gs-slc/resize", |b| {
        b.iter(|| wire::split(black_box(0x03c0_1234)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
