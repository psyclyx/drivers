//! Header correction and 1080p RAW10 row checksum.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let line = [0x35; 2400];
    c.bench_function("mipi_crc", |b| b.iter(|| mipi::crc(black_box(&line))));
    let header = 0x4009_602b;
    let good = header | u32::from(mipi::ecc26(header)) << 24;
    c.bench_function("mipi_repair26", |b| {
        b.iter(|| mipi::repair26(black_box(good ^ 1)));
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
