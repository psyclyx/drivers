//! SMP2P signal dispatch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_smp2p::Edges;
fn bench(c: &mut Criterion) {
    let mask = Edges::both(0x0f0f_0f0f);
    c.bench_function("qcom-smp2p/edges", |b| {
        b.iter(|| mask.active(black_box(0xf0), black_box(0x5a), 0));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
