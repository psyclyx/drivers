//! Trigger packing, event-ring decoding and sequencer instructions.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use cs40l26::{Wave, irq::Queue, wseq::Op};
fn bench(c: &mut Criterion) {
    c.bench_function("cs40l26_trigger", |b| {
        b.iter(|| black_box(Wave::Open(2)).command());
    });
    c.bench_function("cs40l26_queue", |b| {
        b.iter(|| Queue::parse(black_box([0x0280_6000, 16, 0x0280_6010, 0x0280_6004])));
    });
    let words = [0, 5, 0, 0x74, 0, 4, 0x11, 0x33];
    c.bench_function("cs40l26_wseq", |b| b.iter(|| Op::decode(black_box(&words))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
