//! MIU ROM and USB descriptor preparation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_etr_miu::{Function, Ports, wire::USB3_BYTES};
use usb::Speed;
fn bench(c: &mut Criterion) {
    c.bench_function("etr-miu/rom", |b| {
        b.iter(|| black_box(Ports::GS101).words());
    });
    let f = Function {
        interface: 2,
        endpoint: 3,
    };
    let mut buf = [0; USB3_BYTES];
    c.bench_function("etr-miu/function", |b| {
        b.iter(|| f.descriptors(Speed::Super, black_box(&mut buf)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
