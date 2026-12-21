//! Secure heap geometry and firmware metadata.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_secure_buffer::{Config, Kind, wire};
fn bench(c: &mut Criterion) {
    let cfg = Config {
        alignment: 65536,
        protection_id: 4,
        kind: Kind::Chunks,
        video_padding: false,
        dynamic: false,
    };
    c.bench_function("gs secure layout", |b| {
        b.iter(|| black_box(cfg).layout(black_box(8_294_400)));
    });
    c.bench_function("gs secure tag", |b| {
        b.iter(|| wire::tag(black_box(0x4080_0000), black_box(4)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
