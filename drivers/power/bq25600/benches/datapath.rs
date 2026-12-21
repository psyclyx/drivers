//! Charge voltage and status fields.
#![allow(missing_docs)]
use bq25600::wire;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    c.bench_function("bq_voltage", |b| {
        b.iter(|| wire::voltage_code(black_box(4340)));
    });
    c.bench_function("bq_status", |b| {
        b.iter(|| wire::Status::decode(black_box(0x74), black_box(8), 0, 0x80));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
