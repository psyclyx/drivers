//! Decode Booker cache and crosspoint reports.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_booker::{Detail, Kind};
fn bench(c: &mut Criterion) {
    for (name, kind) in [("booker/cache", Kind::Hnf), ("booker/crosspoint", Kind::Xp)] {
        c.bench_function(name, |b| {
            b.iter(|| black_box(Detail::parse(kind, black_box(0x4fa2_0102_4100_0012))));
        });
    }
}
criterion_group!(benches, bench);
criterion_main!(benches);
