//! RPM demand aggregation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rpm_regulator::{Key, Parameters, Type};
fn bench(c: &mut Criterion) {
    let ty = Type::Smps;
    let left = Parameters::EMPTY
        .enabled(true)
        .with(ty, Key::Current, 77)
        .unwrap();
    let right = Parameters::EMPTY
        .enabled(false)
        .with(ty, Key::Current, 63)
        .unwrap()
        .with(ty, Key::PinEnable, 9)
        .unwrap();
    c.bench_function("regulator-votes", |b| {
        b.iter(|| black_box(black_box(left).aggregate(ty, black_box(&right))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
