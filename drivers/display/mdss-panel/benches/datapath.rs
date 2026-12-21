//! Decode descriptor tables.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use mdss_panel_model::config;
fn bench(c: &mut Criterion) {
    let on = config().on;
    c.bench_function("mdss_panel_validate", |b| {
        b.iter(|| black_box(on).validate());
    });
    c.bench_function("mdss_panel_packet", |b| {
        b.iter(|| black_box(on).split());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
