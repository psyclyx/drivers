//! Packet encoding and message decoding.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_icp::{
    Core,
    wire::{Message, Op, Packet},
};
fn bench(c: &mut Criterion) {
    c.bench_function("icp_frame_command", |b| {
        b.iter(|| Packet::buffer(Core::Ipe, Op::Frame, [1, black_box(7)], 3, 0x8100_0000));
    });
    let words = [40, 0x102_000e, 6, 1, 0, 7, 0, 0, 0, 0];
    c.bench_function("icp_frame_answer", |b| {
        b.iter(|| Message::parse(Core::Ipe, black_box(&words)));
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
