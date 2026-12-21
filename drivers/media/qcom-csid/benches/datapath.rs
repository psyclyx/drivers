//! Idle decoder IRQ cost and path planning.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, PacketId, Phy, Raw};
use hw::ArrayMmio;
use qcom_csid::{Config, Controller, Output, Path, Route};
fn bench(c: &mut Criterion) {
    let route = Route::new(PacketId::new(3, Raw::Bits10.dt()).unwrap(), Output::Plain);
    let cfg = Config::new(1, Lanes::new(Phy::Dphy, &[0, 1]).unwrap()).route(Path::Rdi0, route);
    let mmio = ArrayMmio::<1024>::new();
    let irq = Controller::new(&mmio, cfg).unwrap().irq_handle();
    c.bench_function("csid_idle_irq", |b| {
        b.iter(|| black_box(&irq).take_irq());
    });
    c.bench_function("csid_plan", |b| {
        b.iter(|| black_box(&cfg).plan());
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
