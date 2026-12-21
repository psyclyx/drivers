//! Position and NMEA conversion.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_loc::{Fix, Sentence};
use qmi::loc::fix;
fn bench(c: &mut Criterion) {
    let report = fix::Report {
        latitude: Some(4.25f64.to_bits()),
        longitude: Some((-8.5f64).to_bits()),
        height: Some(12.5f32.to_bits()),
        speed: Some(3.125f32.to_bits()),
        ..Default::default()
    };
    c.bench_function("position", |b| {
        b.iter(|| black_box(Fix::from_report(black_box(&report))));
    });
    c.bench_function("sentence", |b| {
        b.iter(|| black_box(Sentence::parse(black_box(b"$PTEST,1,,3*68\r\n"))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
