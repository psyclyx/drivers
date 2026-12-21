//! QDSS threshold and flush register preparation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_qdss::{Block, Usb, wire::count};
fn bench(c: &mut Criterion) {
    c.bench_function("qdss/count", |b| b.iter(|| count(black_box(65_536))));
    c.bench_function("qdss/flush", |b| {
        b.iter(|| black_box(Usb::new(Block::B1024)).flush(black_box(0)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
