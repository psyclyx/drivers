//! Header decode and ST padding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use st21nfc::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("st21_idle", |b| {
        b.iter(|| wire::idle(black_box([126, 64, 1])));
    });
    c.bench_function("st21_decode", |b| {
        b.iter(|| nci::Tag::decode(black_box([96, 6, 3])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
