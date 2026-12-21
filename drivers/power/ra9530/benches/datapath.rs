//! RA9530 power channel framing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ra9530::{
    channel::{Kind, header},
    wire,
};
fn bench(c: &mut Criterion) {
    c.bench_function("ra9530/status", |b| {
        b.iter(|| wire::charge_packet(black_box(47)));
    });
    c.bench_function("ra9530/header", |b| {
        b.iter(|| header(Kind::Data, black_box(1024)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
