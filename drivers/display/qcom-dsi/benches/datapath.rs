//! Frame setup and command headers.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use dsi_model::{CLIENT, LINK};
use qcom_dsi::{
    Config,
    wire::{Frame, embedded},
};
fn bench(c: &mut Criterion) {
    let config = Config::new(LINK, 12, 8);
    c.bench_function("qcom_dsi_frame", |b| {
        b.iter(|| Frame::new(black_box(config)));
    });
    let header = CLIENT.command(&[0x51, 3, 4]).header(0).unwrap();
    c.bench_function("qcom_dsi_header", |b| {
        b.iter(|| embedded(black_box(header), false));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
