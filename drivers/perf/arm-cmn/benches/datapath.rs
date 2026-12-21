//! Event decoding and local-to-global routing.
#![allow(missing_docs)]
use arm_cmn::{Event, wire};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    c.bench_function("arm-cmn/decode", |b| {
        b.iter(|| black_box(Event::parse(black_box([0x0205_0105_8002_7770, 0, 1]))));
    });
    c.bench_function("arm-cmn/pairing", |b| {
        b.iter(|| black_box(wire::pairing(black_box(3), black_box(0x1b), black_box(7))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
