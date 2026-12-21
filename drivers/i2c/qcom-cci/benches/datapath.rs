//! CCI command packing and sizing.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_cci::{Operation, Revision, wire};
fn bench(c: &mut Criterion) {
    c.bench_function("cci_packet", |b| {
        b.iter(|| wire::packet(black_box(&[0x5a; 11]), true));
    });
    let revision = Revision::decode(0x2000_0001).unwrap();
    c.bench_function("cci_size", |b| {
        b.iter(|| Operation::Write(black_box(&[0; 113])).plan(revision, 37_500_000));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
