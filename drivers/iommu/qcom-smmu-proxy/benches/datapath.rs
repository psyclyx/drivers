//! Message composition and parsing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_smmu_proxy::{Access, Bank, Request, wire};
use qcom_smmu_proxy_model::response;
fn bench(c: &mut Criterion) {
    let r = Request::Map {
        handle: 7,
        bank: Bank::DISPLAY,
        access: Access::for_camera(1),
    };
    let mut raw = [0; wire::REQUEST];
    c.bench_function("request", |b| {
        b.iter(|| black_box(black_box(r).write(&mut raw).unwrap()));
    });
    let raw = response(1, 0, &[0x1000, 0x1000]);
    c.bench_function("response", |b| {
        b.iter(|| black_box(wire::Response::parse(black_box(&raw)).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
