//! SIA8109 scene encoding and boost decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use sia8109::{Boost, Scene};
fn bench(c: &mut Criterion) {
    c.bench_function("sia8109_scene", |b| {
        b.iter(|| black_box(Scene::Playback).message());
    });
    c.bench_function("sia8109_boost", |b| {
        b.iter(|| Boost::decode(black_box(0xc6)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
