//! Attribute packing and one counter sample.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::testing::ZeroMmio;
use qcom_llcc::{Pmu, pmu::CANOE_CPUS, table};
fn bench(c: &mut Criterion) {
    let slices = table::canoe(0);
    c.bench_function("llcc/attributes", |b| {
        b.iter(|| black_box(slices[11]).attr2());
    });
    let mut pmu = Pmu::new(ZeroMmio, CANOE_CPUS);
    c.bench_function("llcc/sample", |b| b.iter(|| pmu.sample(black_box(3))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
