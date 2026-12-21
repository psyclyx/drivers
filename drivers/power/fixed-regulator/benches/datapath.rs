//! Voltage request and selection policy.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use fixed_regulator::Config;
use gpio::Line;
fn bench(c: &mut Criterion) {
    let cfg = Config::switched(
        Line {
            pin: 1,
            active_low: true,
        },
        Some(1_800_000),
    );
    c.bench_function("fixed-regulator/voltage", |b| {
        b.iter(|| black_box(&cfg).supports(black_box(1_750_000), 1_850_000));
    });
    c.bench_function("fixed-regulator/target", |b| {
        b.iter(|| black_box(&cfg).target(black_box(false)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
