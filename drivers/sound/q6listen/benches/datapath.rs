//! Listen parameter headers and keyword event delivery.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use q6::{
    Id,
    lsm::{Detection, Layout, Property, Record, opcode},
};
fn bench(c: &mut Criterion) {
    let mut dst = [0; 128];
    c.bench_function("q6listen/confidence", |b| {
        b.iter(|| {
            let record = Record {
                id: Id::new(3, 7),
                property: Property::MultiConfidence(4, black_box(&[57; 8])),
            };
            black_box(record.encode(Layout::V3, &mut dst).unwrap())
        });
    });
    let mut event = [0u8; 74];
    event[8] = 2;
    event[9] = 64;
    c.bench_function("q6listen/detection", |b| {
        b.iter(|| black_box(Detection::parse(opcode::DETECTION_V3, black_box(&event)).unwrap()));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
