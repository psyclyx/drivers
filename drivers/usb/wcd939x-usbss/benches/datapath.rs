//! Mode decoding and route construction.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use wcd939x_usbss::{Mode, Orientation, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("mode", |b| b.iter(|| Mode::from_cell(black_box(3))));
    c.bench_function("aux_route", |b| {
        b.iter(|| wire::aux_route(black_box(Orientation::Cc2)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
