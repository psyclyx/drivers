//! Reading all DDR modes.
#![allow(missing_docs)]
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use qcom_rpmh_stats::Residency;
use qcom_rpmh_stats_model::{Model, stats};
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let s = Sim::new(Model::new(), DMA_BASE);
    let counters = stats(s.mmio());
    let mut out = [Residency::default(); 20];
    c.bench_function("rpmh-stats/residency", |b| {
        b.iter(|| {
            black_box(counters.residency(&mut out).unwrap());
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
