//! Format checks and link rates.
#![allow(missing_docs)]
use btfm_swr::{Codec, Dai, Params};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let p = Params {
        hz: 48_000,
        channels: 1,
        codec: Codec::Double,
    };
    c.bench_function("btfm_format", |b| {
        b.iter(|| black_box(p).check(black_box(Dai::Playback)));
    });
    c.bench_function("btfm_link_rate", |b| {
        b.iter(|| black_box(p.codec).link_rate(black_box(48_000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
