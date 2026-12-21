//! Frame and PLL setup calculations.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dsi_model::LINK;
use exynos_dsim::{Mode, Pms, Timing, io::payload_word};
fn bench(c: &mut Criterion) {
    c.bench_function("exynos timing", |b| {
        b.iter(|| Timing::calculate(black_box(Mode::new(LINK)), 1368));
    });
    c.bench_function("exynos pll", |b| {
        b.iter(|| Pms::calculate(24_576_000, black_box(1288)));
    });
    c.bench_function("exynos fifo", |b| {
        b.iter(|| payload_word(black_box(&[1, 2, 3])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
