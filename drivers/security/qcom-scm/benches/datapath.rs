//! SMCCC frame and continuation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::BusAddr;
use qcom_scm::wire;
use scm::service::Pas;
use smccc::Width;
fn bench(c: &mut Criterion) {
    let r = Pas(1).init(BusAddr(0x1000));
    c.bench_function("scm/frame", |b| {
        b.iter(|| wire::frame(black_box(&r), Width::Smc64, BusAddr(0)));
    });
    c.bench_function("scm/continue", |b| {
        b.iter(|| wire::continuation(black_box([0; 8]), black_box(&[1; 8])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
