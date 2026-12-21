//! State to firmware encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_cooling::{Band, Rail};
fn bench(c: &mut Criterion) {
    let rail = Rail::new(&[16, 64, 128, 192]).unwrap();
    c.bench_function("qcom-cooling/regulator", |b| {
        b.iter(|| rail.level(black_box(2)));
    });
    c.bench_function("qcom-cooling/band", |b| {
        b.iter(|| Band::from_state(black_box(5)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
