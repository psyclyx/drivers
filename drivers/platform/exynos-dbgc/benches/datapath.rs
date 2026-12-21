//! Plugin frame constructors.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_dbgc::{
    Mode,
    plugins::{Detector, Scan},
};
fn bench(c: &mut Criterion) {
    c.bench_function("dbgc/layout", |b| {
        b.iter(|| Mode::Polling.header(black_box(1)));
    });
    c.bench_function("dbgc/cpu", |b| {
        b.iter(|| {
            Detector::Counter {
                cpu: black_box(6),
                counter: Some(7),
            }
            .frame()
        });
    });
    c.bench_function("dbgc/scan", |b| {
        b.iter(|| {
            Scan::Block {
                index: black_box(41),
                enabled: true,
            }
            .frame()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
