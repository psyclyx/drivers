//! Frame composition and one exchange.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use qcom_spcom::{Buffer, Channel, Timeouts, wire};
use qcom_spcom_model::{Model, frame};
fn bench(c: &mut Criterion) {
    let body = [7; wire::BODY];
    let b = [Buffer {
        offset: 16,
        address: 0x8000_0000,
    }];
    let mut dst = [0; wire::TX];
    c.bench_function("frame", |x| {
        x.iter(|| black_box(wire::frame(&mut dst, 1, black_box(&body), &b).unwrap()));
    });
    let mut app = Model::default();
    let mut ch = Channel::new(Timeouts::LINUX);
    ch.open(&NopHal).unwrap();
    c.bench_function("empty poll", |x| {
        x.iter(|| black_box(ch.next(&mut app, &NopHal, &mut dst).unwrap()));
    });
    let raw = frame(1, &body);
    c.bench_function("parse", |x| {
        x.iter(|| black_box(wire::parse(black_box(&raw)).unwrap().0));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
