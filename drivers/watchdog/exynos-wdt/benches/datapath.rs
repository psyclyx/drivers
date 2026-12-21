//! Watchdog reload calculation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_wdt::Counter;
fn bench(c: &mut Criterion) {
    c.bench_function("watchdog pair", |b| {
        b.iter(|| {
            let primary = Counter::new(black_box(24_000_000), black_box(15)).unwrap();
            (primary, primary.warning(black_box(80)).unwrap())
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
