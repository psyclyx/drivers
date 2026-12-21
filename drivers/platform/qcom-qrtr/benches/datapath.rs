//! Packet dispatch and credit accounting.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_qrtr::flow;
use qrtr::Frame;
fn bench(c: &mut Criterion) {
    c.bench_function("qrtr window", |b| b.iter(|| flow::next(black_box(4))));
    let mut data = [0; 96];
    let header = qrtr::Header::new(
        qrtr::Kind::Data,
        qrtr::Address::new(1, 2),
        qrtr::Address::new(3, 4),
    );
    header.encode(&mut data, &[0x55; 64]).unwrap();
    c.bench_function("qrtr data parse", |b| {
        b.iter(|| Frame::parse(black_box(&data)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
