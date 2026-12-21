//! Brightness and flash budget.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_wled_model::{BATTERY, CONFIG};
fn bench(c: &mut Criterion) {
    c.bench_function("wled_level", |b| {
        b.iter(|| CONFIG.width.level(black_box(128)));
    });
    c.bench_function("wled_budget", |b| {
        b.iter(|| black_box(BATTERY).budget(6, 3, 50));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
