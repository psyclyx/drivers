//! Packed header and payload sizing.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use afbc::{Block, Format, Layout};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    c.bench_function("afbc-layout", |b| {
        b.iter(|| {
            Layout::new(
                black_box(Format::P010),
                black_box(Block::Wide),
                black_box(1920),
                black_box(1080),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
