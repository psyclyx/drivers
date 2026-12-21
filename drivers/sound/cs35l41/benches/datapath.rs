//! SPI commands, serial clock codes and factory OTP unpacking.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use cs35l41::{otp, spi_port, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("cs35l41_header", |b| {
        b.iter(|| spi_port::header(black_box(0x4800), true));
    });
    c.bench_function("cs35l41_clock", |b| {
        b.iter(|| wire::clocks(black_box(3_072_000)));
    });
    let otp = [0x1122_3344; 32];
    c.bench_function("cs35l41_trims", |b| {
        b.iter(|| otp::decode(black_box(&otp), otp::Map::Second).fold(0, |v, t| v ^ t.value));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
