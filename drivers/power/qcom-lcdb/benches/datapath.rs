//! Bias ramp selector calculation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_lcdb::Outputs;
fn bench(c: &mut Criterion) {
    let start = Outputs {
        ldo: 4_500_000,
        ncp: 5_650_000,
    };
    let end = Outputs {
        ldo: 5_700_000,
        ncp: 4_200_000,
    };
    c.bench_function("lcdb/step", |b| {
        b.iter(|| {
            black_box(start)
                .step(black_box(end))
                .unwrap()
                .voltages(150_000)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
