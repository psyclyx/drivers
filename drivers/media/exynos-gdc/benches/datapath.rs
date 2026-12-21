//! Geometry and image-creation cost on a preallocated grid.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use blit::Storage;
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_gdc::{Format, Grid, Image, Job, Pixel, Revision, Scale, Warp};
fn bench(c: &mut Criterion) {
    let frame = |n, w, h| Image::new(Format::new(Pixel::P010), w, h, Storage::one(n));
    let job = Job::new(
        17,
        frame(0, 4096, 2160),
        frame(1, 3840, 2160),
        Warp::Output(Grid::IDENTITY),
    );
    c.bench_function("gdc_geometry", |b| {
        b.iter(|| {
            let j = black_box(job);
            black_box(Scale::new(Revision::V11, &j.source, &j.destination, j.warp).unwrap())
        });
    });
    c.bench_function("gdc_grid_and_register_size", |b| {
        b.iter(|| black_box(black_box(job).loader_bytes(Revision::V11).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
