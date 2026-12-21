//! PLL rounding and RCG counter encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_cc::{tree::Frequency, wire::Multiplier};
fn bench(c: &mut Criterion) {
    c.bench_function("pll factor", |b| {
        b.iter(|| Multiplier::for_rate(black_box(1_120_000_000)));
    });
    let f = Frequency {
        m: 384,
        n: 15625,
        ..Frequency::XO
    };
    c.bench_function("serial counters", |b| {
        b.iter(|| black_box(f).counters(16, 1, 2));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
