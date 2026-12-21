//! Command and channel selection.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_spmi::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("spmi_command", |b| {
        b.iter(|| wire::command(true, black_box(0x40), black_box(8)));
    });
    c.bench_function("spmi_offset", |b| {
        b.iter(|| wire::offset(black_box(511), black_box(0), true));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
