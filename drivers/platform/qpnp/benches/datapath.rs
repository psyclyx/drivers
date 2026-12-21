//! QPNP fields.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qpnp::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("qpnp_ldo", |b| {
        b.iter(|| wire::ldo(black_box(3_000_000)));
    });
    c.bench_function("qpnp_thermal", |b| {
        b.iter(|| wire::stage(black_box(true), black_box(0x40)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
