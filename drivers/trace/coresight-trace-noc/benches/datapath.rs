//! Building the control word.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight::TraceId;
use coresight_trace_noc::{Layout, Packets};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let p = Packets::new(Layout::V2, TraceId::new(1).unwrap());
    c.bench_function("trace-noc/control", |b| {
        b.iter(|| black_box(&p).control(black_box(0)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
