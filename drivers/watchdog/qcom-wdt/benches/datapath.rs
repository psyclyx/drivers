//! APSS watchdog deadline conversion.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_wdt::{Config, wire::threshold};
fn bench(c: &mut Criterion) {
    c.bench_function("wdt/threshold", |b| {
        b.iter(|| {
            threshold(
                black_box(Config::APSS.timeouts.bark),
                black_box(Config::APSS.hz),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
