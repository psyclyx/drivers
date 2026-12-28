//! Setpoint and status codes.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hl7603::{Output, Path};
fn benches(c: &mut Criterion) {
    c.bench_function("hl7603_output", |b| {
        b.iter(|| Output::exact(black_box(3400)));
    });
    c.bench_function("hl7603_status", |b| {
        b.iter(|| Path::decode(black_box(0x10)));
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
