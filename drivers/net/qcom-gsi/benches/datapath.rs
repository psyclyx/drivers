//! GPI and GCI descriptor creation and event decode.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, Segment};
use qcom_gsi::{Part, wire::Event};
fn bench(c: &mut Criterion) {
    let fragment = Part::Data(Segment::new(BusAddr(0x1000), 1500));
    c.bench_function("gsi/tre", |b| {
        b.iter(|| black_box(fragment).gpi(true, false, true).unwrap().bytes());
    });
    c.bench_function("gsi/coalescing", |b| {
        b.iter(|| black_box(fragment).gci(3).unwrap().bytes());
    });
    let mut e = [0u8; 16];
    e[11] = 2;
    e[14] = 0x22;
    c.bench_function("gsi/completion", |b| {
        b.iter(|| Event::decode(black_box(&e), 0).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
