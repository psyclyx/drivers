//! Identity and lot-code decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_chipid::{Identity, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("chipid", |b| {
        b.iter(|| Identity::decode(black_box(0x0987_5001), 0x0102_0000, 3));
    });
    c.bench_function("lot", |b| b.iter(|| wire::lot_code(black_box(0x1234_5678))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
