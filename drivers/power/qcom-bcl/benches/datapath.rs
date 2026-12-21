//! ADC decoding and current comparator selection.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_bcl::{CurrentTrip, Scale};
fn bench(c: &mut Criterion) {
    c.bench_function("bcl/adc", |b| {
        b.iter(|| Scale::PMIC5.current(black_box(0xe8)));
    });
    c.bench_function("bcl/limit", |b| {
        b.iter(|| Scale::PMIC5.encode(CurrentTrip::High, black_box(3400)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
