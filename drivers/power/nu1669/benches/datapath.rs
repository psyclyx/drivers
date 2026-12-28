//! Event classification and measurement checks.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use nu1669::{Events, Limits, Sample};
fn benches(c: &mut Criterion) {
    let limits = Limits {
        output_mv: 20_000,
        rectifier_mv: 22_000,
        output_ma: 2_500,
        junction: 100,
    };
    c.bench_function("nu1669_supervise", |b| {
        b.iter(|| limits.check(Sample::decode(black_box([0x10; 12])), black_box(true)));
    });
    c.bench_function("nu1669_events", |b| {
        b.iter(|| Events(black_box(0x80)).faults(black_box(false)));
    });
}
criterion_group!(datapath, benches);
criterion_main!(datapath);
