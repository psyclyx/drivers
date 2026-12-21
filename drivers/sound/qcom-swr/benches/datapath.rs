//! Command FIFO and frame encoders.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_swr::{Clock, regs::FrameControl, wire::command};
fn bench(c: &mut Criterion) {
    let clock = Clock::Mhz12p288;
    let frame = clock.shape(12_288_000).unwrap();
    c.bench_function("swr_command", |b| {
        b.iter(|| command(black_box(1), black_box(0x3018), 5, None).unwrap());
    });
    c.bench_function("swr_frame", |b| {
        b.iter(|| {
            clock
                .control(black_box(12_288_000), black_box(frame), FrameControl(0))
                .unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
