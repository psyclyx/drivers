//! Packed timestamp wrap.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_boot_metrics::{Interval, Record};
fn bench(c: &mut Criterion) {
    c.bench_function("boot interval", |b| {
        b.iter(|| {
            Interval::Linux.between(
                Record(black_box(0x8a7f_f000)).timestamp(),
                Record(black_box(0x8c00_0010)).timestamp(),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
