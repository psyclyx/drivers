//! Retained restart record.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_pshold::Reason;
fn bench(c: &mut Criterion) {
    c.bench_function("pshold/reason", |b| {
        b.iter(|| {
            let r = Reason::Oem(black_box(10));
            (r.imem(), r.stored())
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
