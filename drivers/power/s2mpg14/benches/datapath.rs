//! Enable, voltage and meter conversion.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use s2mpg14::{Chip, Mode, Rail, meter::Quantity};
fn bench(c: &mut Criterion) {
    let chip = Chip::S2mpg15;
    let d = chip.descriptor(Rail::BuckC).unwrap();
    let scale = chip.scale(Rail::BuckC).unwrap();
    c.bench_function("s2mpg14/voltage", |b| {
        b.iter(|| d.range.map(black_box(704_000), black_box(710_000)));
    });
    c.bench_function("s2mpg14/enable", |b| {
        b.iter(|| d.encode(black_box(Mode::Normal)));
    });
    c.bench_function("s2mpg14/accumulated", |b| {
        b.iter(|| {
            scale.mean(
                Quantity::Power,
                black_box(549_755_813_888),
                black_box(131_072),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
