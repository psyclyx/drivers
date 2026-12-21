//! Native GLINK header parsing and FIFO arithmetic.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_glink::{fifo, wire::Header};
fn bench(c: &mut Criterion) {
    c.bench_function("qcom-glink/decode", |b| {
        b.iter(|| Header::decode(black_box([9, 0, 7, 0, 64, 0, 0, 0])).unwrap());
    });
    c.bench_function("qcom-glink/available", |b| {
        b.iter(|| fifo::available(16384, black_box(128), black_box(8192)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
