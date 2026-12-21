//! Pin level and field update.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_pinctrl::{Controller, Group, wire};
use gpio::Gpio;
use hw::testing::ZeroMmio;
fn bench(c: &mut Criterion) {
    let ctrl = Controller::new(ZeroMmio, Group::Alive);
    let p = Group::Alive.named("gpa4", 0).unwrap();
    c.bench_function("pinctrl_sample", |b| {
        b.iter(|| black_box(&ctrl).get(black_box(p)));
    });
    c.bench_function("pinctrl_field", |b| {
        b.iter(|| wire::nibble(black_box(0), black_box(3), 15));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
