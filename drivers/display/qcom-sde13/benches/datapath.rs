//! Scene validation, blend factors and tile layout.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use fb::{Format, Geometry};
use hw::{BusAddr, Segment};
use qcom_sde13::{Footprint, Frame, Pipe, Pipes, Plane, mixer::Factors, scaler::Scaler};
use scanout::{Blend, Image, Layer, Rect};
fn bench(c: &mut Criterion) {
    let bounds = Rect::from_size(1272, 2772);
    let layer = Layer::full(Image::rgb(
        Geometry::new(1272, 2772, 5120, Format::Argb8888).unwrap(),
        Segment::new(BusAddr(4096), 2772 * 5120),
    ));
    let planes = [
        Plane::new(Pipe::Dma0, &layer, 0),
        Plane::new(Pipe::Dma1, &layer, 1),
    ];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    c.bench_function("sde13 validate", |b| {
        b.iter(|| black_box(&frame).validate(bounds, Pipes::ALL));
    });
    let mut film = layer;
    film.dst = Rect::from_size(640, 1400);
    c.bench_function("sde13 scaler", |b| {
        b.iter(|| Scaler::calculate(black_box(&film)));
    });
    c.bench_function("sde13 factors", |b| {
        b.iter(|| Factors::calculate(black_box(Blend::OPAQUE)));
    });
    c.bench_function("sde13 ubwc", |b| {
        b.iter(|| Footprint::calculate(black_box(1272), 2772));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
