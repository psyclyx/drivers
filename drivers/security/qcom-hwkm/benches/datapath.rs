//! Parse a storage command header.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_hwkm::wire::Header;
fn bench(c: &mut Criterion) {
    c.bench_function("hwkm/header", |b| {
        b.iter(|| black_box(Header::parse(black_box(0x39b1_8141))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
