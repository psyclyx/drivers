//! CDM frame construction and interrupt handling.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::Bayer;
use hw::{ArrayMmio, BusAddr, dma::HostDma};
use qcom_ope::{
    Config, Controller, Frame, Pack, Plane, Port, Read, Stripe, Unpack, Work, Write, regs,
};

fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<6144>::new();
    let input = HostDma::new([0u8; 256], BusAddr(0x1000));
    let output = HostDma::new([0u8; 512], BusAddr(0x2000));
    let engine = Controller::new(&mmio, input, output, Config::default()).unwrap();
    let irq = engine.irq_handle();
    mmio.set_word(regs::TOP_STATUS.offset, 6);
    c.bench_function("ope_irq", |b| {
        b.iter(|| black_box(&irq).take_irq());
    });
    let p = Plane::new(0, 8, 2, 8);
    let stripes = [Stripe::raw(Bayer::Bggr, Read::new(p, Unpack::Plain8))
        .output(Port::VideoY, Write::new(p, Pack::Plain8))
        .unwrap(); 4];
    let frames = [Frame::new(&stripes)];
    let mut program = [0; 1024];
    c.bench_function("ope_four_stripes", |b| {
        b.iter(|| {
            Work::Batch(black_box(&frames)).encode(engine.layout(), None, black_box(&mut program))
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
