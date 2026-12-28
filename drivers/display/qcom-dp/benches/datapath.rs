//! Stream setup arithmetic.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_dp::{Lanes, Link, Rate, Unit, unit::clock_ratio};
fn bench(c: &mut Criterion) {
    let link = Link::new(Rate::Hbr2, Lanes::Four);
    c.bench_function("dp transfer unit", |b| {
        b.iter(|| Unit::calculate(black_box(link), 594_000, 3840, 560, 24));
    });
    c.bench_function("dp clock ratio", |b| {
        b.iter(|| clock_ratio(black_box(540_000), 594_000));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
