//! Reference-rate decoding and serial table lookup.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_cmu::{id, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("cmu PLL", |b| {
        b.iter(|| wire::pll_rate(24_576_000, black_box(0x807d_0201)));
    });
    let steps = id::VDOUT_CLK_HSI0_USI0_USI.steps();
    c.bench_function("cmu USI", |b| {
        b.iter(|| wire::lookup(steps, black_box(24_000_000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
