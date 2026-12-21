//! Stimulus offset and native access selection.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_stm::{Packet, Port, wire};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    c.bench_function("stm/offset", |b| {
        b.iter(|| {
            Port::new(black_box(24)).offset(black_box(Packet::Data {
                timestamped: true,
                marked: false,
            }))
        });
    });
    c.bench_function("stm/width", |b| {
        b.iter(|| wire::width(black_box(19), black_box(8)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
