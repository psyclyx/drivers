//! Checked per-CPU counter access.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_tzlog::Snapshot;
use qcom_tzlog_model::Model;
fn bench(c: &mut Criterion) {
    let m = Model::default();
    let cfg = m.config();
    let img = Snapshot::parse(m.image(), cfg.source, cfg.features).unwrap();
    c.bench_function("tzlog/cpu", |b| {
        b.iter(|| black_box(&img).cpu(black_box(1)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
