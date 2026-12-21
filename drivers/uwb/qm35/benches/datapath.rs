//! Transport, logging, packed UCI and updater inner loops.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qm35::{
    diagnostic::Log,
    image::{CHUNK, checksum},
    wire::Header,
};
fn bench(c: &mut Criterion) {
    c.bench_function("qm35_stc", |b| {
        b.iter(|| {
            let raw = black_box([0xa0, 2, 0xfe, 1]);
            let offer = Header::parse(raw).check(Header::PREPARE).unwrap().unwrap();
            black_box(offer.read().bytes())
        });
    });
    c.bench_function("qm35_log", |b| {
        b.iter(|| black_box(Log::parse(black_box(&[2, 0, 2, 0, 0, 3])).unwrap()));
    });
    let frames = [0x60, 1, 0, 1, 1].repeat(32);
    c.bench_function("qm35_uci_32", |b| {
        b.iter(|| black_box(uci::Frames::new(black_box(&frames)).unwrap().count()));
    });
    let chunk = [0x55; CHUNK];
    c.bench_function("qm35_checksum", |b| {
        b.iter(|| black_box(checksum(black_box(&chunk)).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
