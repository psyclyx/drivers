//! Control and client queue planning and IRQ dispatch.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gcip_mailbox::{Config, Controller, regs::callisto::INTMSR1};
use hw::{BusAddr, dma::HostDma, testing::PresetMmio};

fn datapath(c: &mut Criterion) {
    c.bench_function("gcip/uci DMA planning", |b| {
        b.iter(|| black_box(Config::uci(1024)).layout(black_box(96)).unwrap());
    });
    c.bench_function("gcip/virtual DMA planning", |b| {
        b.iter(|| black_box(Config::vii(15)).layout(black_box(120)).unwrap());
    });
    let data = HostDma::new(
        vec![0; Config::dsp_kci().layout(1).unwrap().bytes()],
        BusAddr(0x1000),
    );
    let m = PresetMmio(&[(INTMSR1.offset, 1)]);
    let ctrl = Controller::<_, _, 1>::new(m, data, Config::dsp_kci()).unwrap();
    let irq = ctrl.irq_handle();
    c.bench_function("gcip/irq top half", |b| {
        b.iter(|| black_box(&irq).take_irq().unwrap());
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
