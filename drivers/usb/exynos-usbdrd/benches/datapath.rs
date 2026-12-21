//! Pure field and analogue coefficient calculations.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dp::{Drive, Rate};
use exynos_usbdrd::{
    EusbTune,
    regs::eusb::{Rx, Tx},
    wire::{equalizer, mpllb},
};
fn bench(c: &mut Criterion) {
    c.bench_function("eusb_vref", |b| {
        b.iter(|| black_box(EusbTune::HsVref(5)).apply(black_box(Tx(0)), Rx(0)));
    });
    c.bench_function("dp_eq", |b| {
        b.iter(|| equalizer(black_box(Rate::Hbr3), black_box(Drive::request(9))));
    });
    c.bench_function("dp_pll", |b| {
        b.iter(|| mpllb(black_box(Rate::Hbr2), black_box(true)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
