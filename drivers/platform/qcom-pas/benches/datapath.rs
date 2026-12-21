//! Decode the latched SMP2P edge mask.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_pas::Lines;
fn bench(c: &mut Criterion) {
    let lines = Lines {
        ready: 1,
        handover: 2,
        stop_ack: 4,
        watchdog: 8,
        fatal: 16,
        ..Lines::default()
    };
    c.bench_function("qcom-pas/irq", |b| {
        b.iter(|| black_box(lines).decode(black_box(13)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
