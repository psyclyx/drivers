//! Resolve one registry page and process an update plus ACK.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use qcom_pdr::{Domain, Lookup, Name, Notifier, Receipt, ServiceState, Timeouts};
use qcom_pdr_model::Model;
#[path = "../tests/common/mod.rs"]
mod common;
fn bench(c: &mut Criterion) {
    let h = NopHal;
    let mut records = [Domain::EMPTY; 32];
    let mut locator = common::locator(&mut records);
    locator.start(&h).unwrap();
    let mut remote = common::registry(32, 32);
    c.bench_function("resolve_32_domains", |b| {
        b.iter(|| {
            locator
                .begin(&h, Lookup::Resolve(black_box(common::SERVICE)))
                .unwrap();
            locator.step(&mut remote, &h).unwrap();
            let event = locator.step(&mut remote, &h).unwrap();
            remote.history.clear();
            remote.offsets.clear();
            black_box(event)
        });
    });
    let mut listener = Model::listener(common::domain());
    let mut receipts = [Receipt::EMPTY; 4];
    let mut ctrl = Notifier::new(common::domain(), &mut receipts, Timeouts::LINUX.notify).unwrap();
    ctrl.start(&h).unwrap();
    c.bench_function("state_update_ack", |b| {
        b.iter(|| {
            listener.update(ServiceState::Up);
            let event = ctrl.step(&mut listener, &h, &mut |_| {}).unwrap();
            ctrl.step(&mut listener, &h, &mut |_| {}).unwrap();
            ctrl.step(&mut listener, &h, &mut |_| {}).unwrap();
            listener.history.clear();
            listener.acknowledgements.clear();
            black_box(event)
        });
    });
    c.bench_function("service_name", |b| {
        b.iter(|| black_box(Name::new(black_box(common::PATH)).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
