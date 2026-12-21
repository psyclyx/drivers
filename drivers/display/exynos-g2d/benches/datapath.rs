//! Compare layout, command sizing and vote calculation for a five-layer job.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use blit::{Access, Rect, Storage};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_g2d::{Block, Config, Family, Format, Image, Job, Layer, Modifier, Pixel, Sbwc, Vote};

fn benches(c: &mut Criterion) {
    let family = Family::Zuma;
    let cfg = Config::new(family);
    let frame = Rect::from_size(1920, 1080);
    let video = Format::new(Pixel::P010, Modifier::Sbwc(Sbwc::Lossless));
    let graphic = Format::new(Pixel::Abgr8888, Modifier::Afbc(Block::Wide));
    let overlay = Format::linear(Pixel::Argb8888);
    let layers = [
        Layer::solid(0xff00_0000, frame),
        Layer::image(Image::new(video, 3840, 2160, Storage::one(0)), frame),
        Layer::image(Image::new(graphic, 1920, 1080, Storage::one(1)), frame),
        Layer::image(
            Image::new(overlay, 320, 320, Storage::one(2)),
            Rect::new(32, 64, 192, 192),
        ),
        Layer::image(
            Image::new(overlay, 512, 128, Storage::one(3)),
            Rect::new(64, 768, 1024, 256),
        ),
    ];
    let job = Job::new(
        Image::new(Format::linear(Pixel::Nv12), 1920, 1080, Storage::one(4)),
        &layers,
        60,
    );
    c.bench_function("g2d/sbwc layout", |b| {
        b.iter(|| {
            black_box(
                black_box(video)
                    .layout(family, Access::Read, 3840, 2160)
                    .unwrap(),
            )
        });
    });
    c.bench_function("g2d/five layer geometry", |b| {
        b.iter(|| black_box(black_box(&job).geometry(family).unwrap()));
    });
    c.bench_function("g2d/measure command list", |b| {
        b.iter(|| black_box(black_box(&job).commands(family).unwrap()));
    });
    c.bench_function("g2d/dual stream vote", |b| {
        let jobs = [job; 2];
        b.iter(|| black_box(Vote::calculate(&cfg, black_box(&jobs)).unwrap()));
    });
}
criterion_group!(group, benches);
criterion_main!(group);
