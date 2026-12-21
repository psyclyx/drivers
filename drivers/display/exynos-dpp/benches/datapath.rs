//! Frame validation and scaling.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_dpp::{Channel, Frame, Plan, layout::filter};
use hw::{BusAddr, Segment};
use scanout::{Image, Layer};
fn bench(c: &mut Criterion) {
    let geo = fb::Geometry::packed(1920, 1080, fb::Format::Xrgb8888).unwrap();
    let l = Layer::full(Image::rgb(geo, Segment::new(BusAddr(0), geo.size() as u32)));
    let frame = Frame::linear(&l);
    c.bench_function("exynos frame", |b| {
        b.iter(|| Plan::calculate(Channel::Graphics(2), black_box(&frame)));
    });
    c.bench_function("filter selection", |b| {
        b.iter(|| filter(black_box(1 << 21)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
