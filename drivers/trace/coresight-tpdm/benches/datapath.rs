//! Monitor signal encoding and checked counter selectors.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_tpdm::{Caps, Discrete, Selector};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let caps = Caps::decode(0x7f, 0x1b, 0x7f0);
    let signals = Discrete::default();
    c.bench_function("tpdm/selector", |b| {
        b.iter(|| {
            Selector::Basic(black_box(31))
                .encode(black_box(caps))
                .unwrap()
        });
    });
    c.bench_function("tpdm/discrete", |b| {
        b.iter(|| black_box(&signals).control(black_box(0)).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
