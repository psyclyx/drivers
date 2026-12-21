//! PPI IRQ read and acknowledgment.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, Phy};
use hw::ArrayMmio;
use qcom_ppi::{Config, Controller, Irq, regs};
fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<128>::new();
    let cfg = Config::new(Lanes::new(Phy::Cphy, &[0, 1]).unwrap());
    let irq = Controller::new(&mmio, cfg).unwrap().irq_handle();
    mmio.set_word(regs::IRQ_STATUS.offset, Irq::FIFO1.0);
    c.bench_function("ppi_irq", |b| {
        b.iter(|| black_box(&irq).take_irq());
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
