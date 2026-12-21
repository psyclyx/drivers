//! Validate reservation geometry.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_memdump::{Record, wire::required};
fn bench(c: &mut Criterion) {
    let records = [Record {
        id: 0x12,
        name: "sensor",
        bytes: 4096,
    }; 64];
    c.bench_function("memdump/reserve", |b| {
        b.iter(|| required(black_box(&records)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
