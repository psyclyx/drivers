//! Thermal request packing and decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_tmu::wire::{Op, Request};
fn bench(c: &mut Criterion) {
    let r = Request {
        data: 0x1234,
        ..Request::new(Op::Threshold, 1)
    };
    c.bench_function("gs-tmu/request", |b| {
        b.iter(|| black_box(r).words());
    });
    c.bench_function("gs-tmu/reply", |b| {
        b.iter(|| r.reply(black_box([0, 0x0001_0011, 0, 0])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
