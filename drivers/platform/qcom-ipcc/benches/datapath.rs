//! Publish one IPCC doorbell.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal};
use qcom_ipcc::{Config, Controller, Route};
fn bench(c: &mut Criterion) {
    let regs = ArrayMmio::<16>::new();
    let mut c0 = Controller::new(&regs, Config::MPROC).unwrap();
    c0.start(&NopHal).unwrap();
    let doorbell = c0.doorbell(Route::new(3, 0)).unwrap();
    c.bench_function("qcom-ipcc/notify", |b| {
        b.iter(|| black_box(&doorbell).notify(&NopHal));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
