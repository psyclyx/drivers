//! Building the register image.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight::TraceId;
use coresight_uetm::{Kind, Program};
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let program = Program::default();
    let id = TraceId::new(1).unwrap();
    c.bench_function("uetm/words", |b| {
        b.iter(|| {
            black_box(&program)
                .words(black_box(Kind::Uncore), id)
                .fold(0, |a, w| a ^ w)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
