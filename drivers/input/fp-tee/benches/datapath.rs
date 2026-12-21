//! Goodix optical notification payload.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use fp_tee::{Event, Touch};
fn bench(c: &mut Criterion) {
    let event = Event::Touch(Touch {
        down: true,
        area_rate: 65,
        x: 310,
        y: 1000,
    });
    c.bench_function("fp-tee/encode", |b| {
        b.iter(|| black_box(event).encode(black_box(true)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
