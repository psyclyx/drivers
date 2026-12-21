//! Ring serializers and sequence checks.
#![allow(missing_docs)]
use brcmfmac::{
    Features,
    wire::message::{Cursor, Submission},
};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, Segment};
fn bench(c: &mut Criterion) {
    c.bench_function("txpost", |b| {
        b.iter(|| {
            let mut msg = Submission::tx(
                0,
                black_box(17),
                &black_box([3; 14]),
                4,
                Segment::new(BusAddr(0x1_0010_0000), 1400),
            );
            msg.position(black_box(Cursor::FIRST));
            msg
        });
    });
    c.bench_function("xor", |b| {
        b.iter(|| Cursor::FIRST.complete(Features::XOR, &black_box([1; 40])));
    });
    c.bench_function("ring", |b| {
        b.iter(|| black_box(Cursor::FIRST).next(black_box(256)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
