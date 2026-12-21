//! Register-level IRQ polling and lane selection.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, Phy};
use hw::ArrayMmio;
use qcom_csiphy::{Config, Controller, Input};
fn bench(c: &mut Criterion) {
    let cfg = Config::new(Input {
        lanes: Lanes::new(Phy::Dphy, &[0, 1]).unwrap(),
        data_rate: 1_000_000_000,
        settle: 7,
    });
    let mmio = ArrayMmio::<1024>::new();
    let irq = Controller::new(&mmio, cfg).unwrap().irq_handle();
    c.bench_function("csiphy_idle_irq", |b| {
        b.iter(|| black_box(&irq).take_irq());
    });
    c.bench_function("csiphy_plan", |b| {
        b.iter(|| black_box(cfg).plan());
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
