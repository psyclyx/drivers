//! Detached, allocation-free IRQ level translation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gpio::Gpio;
use touch_power::Controller;
use touch_power_model::{Bank, config};

fn irq(c: &mut Criterion) {
    let bank = Bank::new(touch_power_model::ModelConfig::default());
    let irq = Controller::new(config()).unwrap().irq_handle();
    c.bench_function("touch/attention", |b| {
        b.iter(|| black_box(irq).sample(|p| black_box(&bank).get(p)).unwrap());
    });
}
criterion_group!(benches, irq);
criterion_main!(benches);
