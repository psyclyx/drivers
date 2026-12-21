//! Per-sample CPU thermal power and reverse mapping.
#![allow(missing_docs)]
use clock::OperatingPoint;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_cooling::{
    Levels,
    power::{Dynamic, Power, Sample},
};
fn bench(c: &mut Criterion) {
    let points = [
        OperatingPoint {
            khz: 1_500_000,
            uv: 800_000,
        },
        OperatingPoint {
            khz: 600_000,
            uv: 700_000,
        },
    ];
    let p = Power::new(
        Levels::new(&points).unwrap(),
        4,
        Dynamic::Coefficient(180),
        None,
    )
    .unwrap();
    let s = Sample {
        current_khz: 1_500_000,
        temperature_mc: 83_000,
        online: 3,
    };
    c.bench_function("gs-cooling/requested", |b| {
        b.iter(|| p.requested(black_box(s), black_box(196)));
    });
    c.bench_function("gs-cooling/power_state", |b| {
        b.iter(|| p.power_state(black_box(380), black_box(s)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
