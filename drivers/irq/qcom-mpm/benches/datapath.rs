//! Compute edge interrupts for wake replay.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_mpm::{Mask, Settings};
fn bench(c: &mut Criterion) {
    let mask = Mask([0x0420_0001; 3]);
    let s = Settings {
        enable: mask,
        rising: mask,
        ..Settings::default()
    };
    c.bench_function("MPM replay", |b| {
        b.iter(|| s.pending(black_box(mask)).replay().count());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
