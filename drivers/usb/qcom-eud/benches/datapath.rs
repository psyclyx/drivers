//! Cable event decode and local register sampling.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, NopHal, hal::block_on};
use qcom_eud::{Cable, Change, Config, Controller, regs};
fn bench(c: &mut Criterion) {
    let mmio = ArrayMmio::<{ regs::SIZE / 4 }>::new();
    mmio.set_word(regs::CSR_EUD_EN.offset, 1);
    let mut controller = Controller::new(&mmio, Config::DIRECT).unwrap();
    block_on(controller.start_local(&NopHal, &mut async |_| true), || {}).unwrap();
    c.bench_function("qcom-eud cable", |b| {
        b.iter(|| {
            black_box(Cable::HANDOFF.apply(Change::decode(
                black_box(12),
                black_box(28),
                black_box(16),
            )))
        });
    });
    c.bench_function("qcom-eud quiet", |b| {
        b.iter(|| black_box(controller.take_irq().unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
