//! Pure transport arithmetic, packet packing, and lane status checks.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dp::Lanes;
use dp::Link;
use dp::Rate;
use dp::Status;
use exynos_dp::{Audio, Depth, Format, Sampling, wire::Transport};
fn datapath(c: &mut Criterion) {
    let link = Link::new(Rate::Hbr2, Lanes::Two);
    c.bench_function("transport", |b| {
        b.iter(|| Transport::new(black_box(link), black_box(148_500), Depth::Eight));
    });
    let audio = Audio::stereo(Sampling::Hz48000, Format::Packed16);
    c.bench_function("audio packet", |b| b.iter(|| black_box(audio).packet()));
    let status = Status([0x77, 0x77, 1, 0, 0x56, 0x23]);
    c.bench_function("adjustment requests", |b| {
        b.iter(|| black_box(status).requests(Lanes::Four));
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
