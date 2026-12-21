//! Channel control and data framing.
#![allow(missing_docs)]
use aoc_channel::{Control, Id, MAX_PACKET, MAX_PAYLOAD, wire::Message};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let id = Id::new(2).unwrap();
    let payload = [0xa5; MAX_PAYLOAD];
    let m = Message {
        id,
        non_wake: true,
        payload: &payload,
    };
    let mut packet = [0; MAX_PACKET];
    c.bench_function("aocc_pack_1020", |b| {
        b.iter(|| black_box(m).encode(black_box(&mut packet)).unwrap());
    });
    m.encode(&mut packet).unwrap();
    c.bench_function("aocc_demux_header", |b| {
        b.iter(|| Message::parse(black_box(&packet)).unwrap());
    });
    c.bench_function("aocc_block", |b| {
        b.iter(|| Control::Block(black_box(id)).encode());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
