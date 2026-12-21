//! QSEE application geometry and register parsing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qtee::app::{Format, Layout, Response};
fn bench(c: &mut Criterion) {
    c.bench_function("qseecom/layout", |b| {
        b.iter(|| Layout::plan(Format::Padded, black_box(1032), black_box(4096)));
    });
    c.bench_function("qseecom/reply", |b| {
        b.iter(|| Response::parse(black_box([1, 0xee02, 13])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
