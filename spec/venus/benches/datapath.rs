//! UBWC footprint and address planning.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use venus::{Grid, Layout, Surface, Tile};

fn datapath(c: &mut Criterion) {
    c.bench_function("UBWC interlace allocation", |b| {
        b.iter(|| {
            Surface::calculate(
                Layout::Ubwc(Tile::Nv12),
                black_box(1920),
                black_box(1080),
                false,
            )
            .unwrap()
        });
    });
    c.bench_function("UBWC packed ten-bit", |b| {
        b.iter(|| {
            Grid::calculate(Layout::Ubwc(Tile::Tp10), black_box(3840), black_box(2160)).unwrap()
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
