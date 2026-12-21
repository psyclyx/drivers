//! Decode hardware errors and resolve the AXI request owner.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_itmon::{Group, Record};
fn bench(c: &mut Criterion) {
    let record = Record {
        group: Group::Nocl0Data,
        raw: [
            50 << 24 | 130 << 16 | 1,
            0x404,
            0x5000,
            0x300f_0001,
            0,
            0x12 << 19,
            0,
        ],
        enabled: 0xffff,
    };
    c.bench_function("itmon/transaction", |b| {
        b.iter(|| black_box(&record).transfer());
    });
    c.bench_function("itmon/client", |b| b.iter(|| black_box(&record).client()));
}
criterion_group!(benches, bench);
criterion_main!(benches);
