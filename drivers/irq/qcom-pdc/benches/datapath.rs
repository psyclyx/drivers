//! Masking and unmasking a pin, as an interrupt chip does.
#![allow(missing_docs)]
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_pdc::{Config, Trigger, regs::VERSION_3_2};
use qcom_pdc_model::{Model, controller};
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let s = Sim::new(Model::new(VERSION_3_2), DMA_BASE);
    let mut pdc = controller(s.mmio());
    let pin = Config::SM8850.pin(61).unwrap();
    pdc.start(&s).unwrap();
    let _ = pdc.configure(pin, Trigger::Rising).unwrap();
    c.bench_function("pdc/enable", |b| {
        b.iter(|| {
            pdc.enable(pin, false).unwrap();
            pdc.enable(pin, true).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
