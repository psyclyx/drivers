//! CPU and cluster selection.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{NopHal, testing::ZeroMmio};
use qcom_lpm::{Controller, Limits, Request};
use qcom_lpm_model::fixture::config;
fn bench(c: &mut Criterion) {
    let mut c0 = Controller::<ZeroMmio, 2, 1>::new([None], config([3], 3)).unwrap();
    c0.start(&NopHal).unwrap();
    c0.begin(&NopHal, &(), &(), Request::idle(0, Limits::ANY))
        .unwrap();
    c0.commit(&NopHal, 0, &(), &mut (), 0).unwrap();
    c.bench_function("last voter", |b| {
        b.iter(|| {
            let plan = c0
                .begin(&NopHal, &(), &(), black_box(Request::idle(1, Limits::ANY)))
                .unwrap();
            c0.commit(&NopHal, 1, &(), &mut (), 0).unwrap();
            c0.exit(&NopHal, 1, &mut ()).unwrap();
            plan
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
