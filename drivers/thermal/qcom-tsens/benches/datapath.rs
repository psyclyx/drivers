//! Conversion and trip register replacement.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_tsens::{Trips, wire::decode};
fn bench(c: &mut Criterion) {
    c.bench_function("tsens/decode", |b| {
        b.iter(|| decode(black_box(0xf0f)));
    });
    let trips = Trips {
        low: Some(-30_000),
        high: Some(90_000),
    };
    c.bench_function("tsens/trips", |b| {
        b.iter(|| black_box(trips).pack(black_box(0)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
