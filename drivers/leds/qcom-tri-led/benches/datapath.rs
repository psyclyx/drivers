//! PWM preparation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_tri_led::{Mode, Setting, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("tri-led/brightness", |b| {
        b.iter(|| {
            wire::prepare(
                black_box(1_000_000),
                Setting::Off,
                Mode::Brightness(black_box(130)),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
