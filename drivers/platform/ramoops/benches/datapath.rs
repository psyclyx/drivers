//! Persistent ring wrap and timestamp parsing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ramoops::{Header, Stamp};
fn bench(c: &mut Criterion) {
    let hdr = Header {
        start: 65_520,
        size: 65_524,
    };
    c.bench_function("ramoops/wrap", |b| {
        b.iter(|| black_box(hdr).append(65_524, black_box(143)));
    });
    c.bench_function("ramoops/header", |b| {
        b.iter(|| Stamp::decode(black_box(b"====1234567890.123456-D\n")));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
