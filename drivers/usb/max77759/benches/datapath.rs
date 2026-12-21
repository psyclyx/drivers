//! CC comparator and transmit fields.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use max77759::{Orientation, Tx, wire};
use max77759_model::packet;
fn bench(c: &mut Criterion) {
    let tx = Tx::Message(packet());
    c.bench_function("max77759/cc", |b| {
        b.iter(|| wire::cc(black_box(10), black_box(0x13), Orientation::Cc1));
    });
    c.bench_function("max77759/command", |b| {
        b.iter(|| black_box(tx).control());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
