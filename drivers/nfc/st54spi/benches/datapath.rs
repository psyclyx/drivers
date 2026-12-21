//! Check independent byte counts.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use st54spi::Counts;
fn bench(c: &mut Criterion) {
    c.bench_function("st54spi/counts", |b| {
        b.iter(|| black_box(Counts::default().add(black_box(260), black_box(260), 4096)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
