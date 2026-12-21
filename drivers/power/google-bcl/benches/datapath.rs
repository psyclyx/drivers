//! Meter filtering and aggregate ceiling calculation.
#![allow(missing_docs)]
use clock::Ceiling;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_bcl::{Config, Governor, Timeouts, Warnings, warning::Meter};
use hw::time::Instant;
fn bench(c: &mut Criterion) {
    let mut filter = Meter::new(0xfff, [26; 12]).unwrap();
    c.bench_function("odpm", |b| {
        b.iter(|| black_box(filter.sample(black_box(&[500; 12])).unwrap()));
    });
    let mut cfg = Config::new([0, 1, 2, 3], Timeouts::LINUX);
    for (i, row) in cfg.warnings.iter_mut().enumerate() {
        row[i % 4] = Ceiling::Rate(u64::try_from(i + 1).unwrap() * 1_000_000);
    }
    let mut g = Governor::new(&cfg).unwrap();
    g.assert(Instant::ZERO, Warnings::ALL).unwrap();
    c.bench_function("aggregate", |b| {
        b.iter(|| black_box(black_box(&g).desired()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
