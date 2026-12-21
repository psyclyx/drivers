//! Serial clock calculation and FIFO words.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_geni::wire;
fn bench(c: &mut Criterion) {
    c.bench_function("geni_spi_clock", |b| {
        b.iter(|| wire::clock(black_box(19_200_000), black_box(12_000_000)));
    });
    c.bench_function("geni_rx_last", |b| {
        b.iter(|| wire::rx_bytes(black_box(0xb000_0010), 16));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
