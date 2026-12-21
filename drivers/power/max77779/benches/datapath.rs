//! Gauge scaling and buck limit encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use max77779::{Sense, charger};
fn bench(c: &mut Criterion) {
    let resistance = Sense::new(200).unwrap();
    c.bench_function("max77779_current", |b| {
        b.iter(|| resistance.current_ua(black_box(0xf023)));
    });
    c.bench_function("max77779_limits", |b| {
        b.iter(|| {
            (
                charger::voltage(black_box(4_200_000)),
                charger::current(black_box(1_800_000)),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
