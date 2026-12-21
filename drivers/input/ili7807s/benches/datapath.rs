//! ILI7807S demo reports and block checks.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use ili7807s::{Coordinates, firmware::crc32, wire};
fn bench(c: &mut Criterion) {
    let mut report = [0; 43];
    report[0] = 0x5a;
    report[42] = 0xa6;
    c.bench_function("ili7807s_report", |b| {
        b.iter(|| wire::decode(black_box(&report), Coordinates::Pixels, (1440, 2560)));
    });
    c.bench_function("ili7807s_crc", |b| {
        b.iter(|| crc32(black_box(&[5; 2048])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
