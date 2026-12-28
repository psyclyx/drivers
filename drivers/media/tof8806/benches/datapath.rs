//! Result decoding and clock correction.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use tof8806::{ClockRatio, Frame, Measure, wire};
fn benches(c: &mut Criterion) {
    let mut page = [0; wire::FRAME_BYTES];
    page[2] = wire::CONTENT_RESULT;
    c.bench_function("tof8806_frame", |b| {
        b.iter(|| Frame::parse(black_box(&page)));
    });
    c.bench_function("tof8806_measure", |b| {
        b.iter(|| black_box(Measure::LINUX).encode(wire::CMD_MEASURE, 900, true));
    });
    let mut ratio = ClockRatio::new();
    ratio.add(0, 1);
    c.bench_function("tof8806_clock", |b| {
        b.iter(|| {
            let mut r = black_box(ratio);
            r.add(66_000, 310_201);
            r.correct(black_box(640))
        });
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
