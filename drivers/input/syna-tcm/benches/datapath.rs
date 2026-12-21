//! TouchComm frame and CRC.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use syna_tcm::{report::Layout, wire};
fn bench(c: &mut Criterion) {
    let layout = Layout::parse(&[0x18, 8, 1, 6, 4, 7, 4, 8, 12, 9, 12, 3, 0]).unwrap();
    c.bench_function("syna_tcm_packed", |b| {
        b.iter(|| layout.decode(black_box(&[1, 0x10, 0xff, 0x4f, 0x42]), 10, 19));
    });
    c.bench_function("syna_tcm_crc16", |b| {
        b.iter(|| wire::crc16(0xffff, black_box(&[5; 1024])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
