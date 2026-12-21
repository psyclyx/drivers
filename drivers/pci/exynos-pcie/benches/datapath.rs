//! Inbound messages and BAR window lookup.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_pcie::{Pending, Region, wire::group};
fn bench(c: &mut Criterion) {
    let mem = Region {
        base: 0x2_0000_0000,
        target: 0x1100_0000,
        size: 0x40_0000,
    };
    c.bench_function("region", |b| {
        b.iter(|| black_box(mem).translate(black_box(mem.base + 16), 4096));
    });
    c.bench_function("vectors", |b| {
        b.iter(|| {
            let pending = black_box(Pending {
                banks: [0x10_0004; 8],
            });
            pending.vectors().fold(0u8, |acc, v| acc ^ v)
        });
    });
    c.bench_function("reserve", |b| {
        b.iter(|| group(black_box(0x00ff_ffff), black_box(4)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
