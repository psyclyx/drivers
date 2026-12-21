//! Bank translation and page splitting.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use at24::{Chip, Geometry};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use i2c::Addr;

fn benches(c: &mut Criterion) {
    let g = Geometry::new(Chip::C08, Addr::new(0x50), 16, 128).unwrap();
    c.bench_function("at24_page_chunk", |b| {
        b.iter(|| black_box(g).chunk(black_box(253), black_box(240), true));
    });
    c.bench_function("at24_bank_chunk", |b| {
        b.iter(|| black_box(g).chunk(black_box(211), black_box(256), false));
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
