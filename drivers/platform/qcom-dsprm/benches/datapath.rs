//! Resource updates and SMEM power acquisition.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, DmaBytes, NopHal, dma::HostDma};
use qcom_dsprm::{
    Command, Config, Controller, Profile, Thermal,
    stats::{self, Power},
    wire,
};
use qcom_dsprm_model::{Host, Model, feature};
fn bench(c: &mut Criterion) {
    let h = NopHal;
    let mut p = Model::default();
    let mut host = Host::default();
    let mut ctrl = Controller::new(Config::LINUX, Profile::EMPTY).unwrap();
    ctrl.open(&h).unwrap();
    ctrl.step(&mut p, &h, &mut host).unwrap();
    ctrl.step(&mut p, &h, &mut host).unwrap();
    let change = Command::Thermal(Thermal { hvx: 2, cdsp: 3 });
    let mut dst = [0; wire::TX];
    c.bench_function("cdsp command encode", |b| {
        b.iter(|| black_box(change.write(black_box(&mut dst)).unwrap()));
    });
    c.bench_function("cdsp thermal", |b| {
        b.iter(|| {
            ctrl.begin(black_box(change)).unwrap();
            let event = ctrl.step(&mut p, &h, &mut host).unwrap();
            p.received.clear();
            black_box(event)
        });
    });
    let bytes = feature(Power {
        version: 1,
        clocks: [2; 8],
        active: [1; 8],
        island: 5,
        collapse: 8,
    });
    let memory: HostDma<[u8; stats::BYTES]> = HostDma::new(bytes, BusAddr(0));
    c.bench_function("power feature parse", |b| {
        b.iter(|| black_box(Power::find(&DmaBytes(black_box(&memory))).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
