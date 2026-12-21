//! FIFO wire format and address encoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_eh::{
    Layout,
    wire::{completed, source},
};
use hw::{BusAddr, Segment};
fn bench(c: &mut Criterion) {
    let page = Segment::new(BusAddr(0x10_0000), 4096);
    c.bench_function("eh/descriptor", |b| {
        b.iter(|| {
            black_box(
                Layout::Split
                    .descriptor(black_box(page), BusAddr(0x20_0000))
                    .unwrap(),
            )
        });
    });
    c.bench_function("eh/source", |b| {
        b.iter(|| black_box(source(black_box(page))));
    });
    c.bench_function("eh/completed", |b| {
        b.iter(|| black_box(completed(512, 1010, 40, black_box(37))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
