//! Scene validation, UBWC plane sizing and chroma steps.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use fb::{Format as Rgb, Geometry};
use hw::{BusAddr, Segment};
use qcom_sde::{Footprint, Frame, Layout, Pipe, Plane, Scaler};
use scanout::{Format, Image, Layer, Rect};
fn bench(c: &mut Criterion) {
    let bounds = Rect::from_size(1920, 1080);
    let image = Image::rgb(
        Geometry::new(1280, 720, 5120, Rgb::Argb8888).unwrap(),
        Segment::new(BusAddr(4096), 720 * 5120),
    );
    let mut layer = Layer::full(image);
    layer.dst = bounds;
    let planes = [Plane::new(Pipe::Vig, &layer, 0)];
    let frame = Frame {
        planes: &planes,
        ..Frame::BLACK
    };
    c.bench_function("sde validate", |b| {
        b.iter(|| black_box(&frame).validate(bounds));
    });
    c.bench_function("sde qseed", |b| {
        b.iter(|| Scaler::calculate(black_box(&layer)));
    });
    c.bench_function("sde ubwc", |b| {
        b.iter(|| Footprint::calculate(Format::Nv12, Layout::Ubwc, black_box(1920), 1080));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
