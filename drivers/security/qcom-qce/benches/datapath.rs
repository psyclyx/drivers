//! CCM formatting and DMA sizing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_qce::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("qce/ccm", |b| {
        b.iter(|| black_box(wire::ccm(black_box(&[0; 11]), 12, true, black_box(2048))));
    });
    c.bench_function("qce/workspace", |b| {
        b.iter(|| black_box(wire::workspace(black_box(0xff01))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
