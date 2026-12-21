//! Voltage selection and slot packing.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use slg51002::{Rail, Slot};
fn benches(c: &mut Criterion) {
    let slot = Slot {
        up: 1,
        down: 4,
        min_up: 2,
        min_down: 3,
        max_up: 0,
        max_down: 1,
    };
    c.bench_function("slg51002_slot", |b| {
        b.iter(|| black_box(slot).patches(black_box(3)));
    });
    let r = Rail::Ldo7.range(7, 195).unwrap();
    c.bench_function("slg51002_voltage", |b| {
        b.iter(|| black_box(r).map(black_box(924_000), black_box(940_000)));
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
