//! Governor curve lookup and counter ratios.
#![allow(missing_docs)]
use arm_memlat::{
    Point, Rule, Table,
    governor::{fraction, frequency},
};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let rows: [Point; 24] = core::array::from_fn(|i| Point {
        khz: (i as u32 + 1) * 120_000,
        target: i as u32 * 50_000,
    });
    let curve = Table::new(Rule::FloorKhz, &rows).unwrap();
    c.bench_function("latency/frequency", |b| {
        b.iter(|| frequency(black_box(1_400_000), black_box(900)));
    });
    c.bench_function("latency/stall", |b| {
        b.iter(|| fraction(black_box(580_000), black_box(1_000_000)));
    });
    c.bench_function("latency/table", |b| {
        b.iter(|| black_box(curve).lookup(black_box(1_350_000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
