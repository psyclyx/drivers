//! Encode a trigger group and condition.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_tgu::{Limits, Program};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let mut p = Program::new(Limits {
        steps: 3,
        conditions: 4,
        registers: 8,
        comparisons: 8,
        lines: 4,
    })
    .unwrap();
    c.bench_function("tgu/program", |b| {
        b.iter(|| {
            p.group(black_box(1), 3, 5, black_box(0x123)).unwrap();
            p.condition(1, black_box(0), 1, 2).unwrap();
            black_box(&p);
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
