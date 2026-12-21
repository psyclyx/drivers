//! Selection and readback.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use pm8008::{Limits, Rail, Reading};
fn bench(c: &mut Criterion) {
    let l = Limits::linux(Rail::L5);
    c.bench_function("round PM8008 voltage", |b| {
        b.iter(|| {
            l.select(
                black_box(Rail::L5),
                black_box(2_780_000),
                black_box(2_800_000),
            )
        });
    });
    c.bench_function("decode PM8008 status", |b| {
        b.iter(|| Reading::decode(black_box(true), black_box(0x83)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
