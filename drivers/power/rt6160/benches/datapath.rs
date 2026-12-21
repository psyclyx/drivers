//! Voltage mapping and settings encoding.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use rt6160::{Settings, Voltage};
fn benches(c: &mut Criterion) {
    c.bench_function("rt6160_voltage_map", |b| {
        b.iter(|| Voltage::within(black_box(3_312_000), black_box(3_400_000)));
    });
    c.bench_function("rt6160_voltage_fields", |b| {
        b.iter(|| {
            Settings::decode(black_box(3), black_box(57), black_box(20)).fields(black_box(false))
        });
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
