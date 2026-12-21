//! PMIC routing and payload packing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use i2c_acpm::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("acpm routing", |b| {
        b.iter(|| wire::route(black_box(1), 10, 0x43));
    });
    c.bench_function("acpm pack", |b| {
        b.iter(|| wire::payload(black_box(&[0xff; 8])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
