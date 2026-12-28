//! Tuning validation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_eusb2_repeater::Tune;
fn bench(c: &mut Criterion) {
    c.bench_function("tune", |b| {
        b.iter(|| Tune::from_cells(black_box([5, 0x57])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
