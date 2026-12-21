//! Checked trigger association.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_cti::{Direction, Routes, Wiring};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let r = Routes::new(Wiring {
        inputs: 255,
        outputs: 255,
        filtered: 1,
        channels: 15,
    });
    c.bench_function("cti/associate", |b| {
        b.iter(|| {
            r.assignment(Direction::Output, black_box(3), black_box(2), true)
                .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
