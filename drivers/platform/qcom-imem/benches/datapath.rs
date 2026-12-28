//! Decoding a modem partition.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_imem::remote::partition;
fn bench(c: &mut Criterion) {
    c.bench_function("imem/partition", |b| {
        b.iter(|| partition(black_box(0x0400_c000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
