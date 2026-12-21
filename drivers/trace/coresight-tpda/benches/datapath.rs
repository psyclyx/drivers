//! TPDA input formatting.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_tpda::{Combined, Format};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let f = Format {
        cmb: Combined::Bits64,
        ..Format::DEFAULT
    };
    c.bench_function("tpda/format", |b| {
        b.iter(|| black_box(f).control(black_box(0x1234), true));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
