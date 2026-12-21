//! Service a high-rate link interrupt.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_csis::{IrqHandle, Revision, regs};
use hw::ArrayMmio;
fn bench(c: &mut Criterion) {
    let m = ArrayMmio::<32>::new();
    m.set_word(regs::SOURCE1.offset, 6);
    m.set_word(regs::START.offset, 3);
    m.set_word(regs::END.offset, 3);
    let irq = IrqHandle::events(&m, Revision::V80);
    c.bench_function("exynos_csis_irq", |b| {
        b.iter(|| black_box(&irq).take_irq());
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
