//! Folding a counter reading.
#![allow(missing_docs)]
use arm_smmu_pmu::Layout;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let l = Layout::parse(0x0300_1f0f).unwrap();
    c.bench_function("smmu-pmu/delta", |b| {
        b.iter(|| black_box(l).delta(black_box(0x8000_0000), black_box(5)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
