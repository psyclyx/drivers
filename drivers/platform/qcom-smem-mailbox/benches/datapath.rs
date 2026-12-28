//! Ring index arithmetic.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_smem_mailbox::ring::Ring;
fn bench(c: &mut Criterion) {
    let ring = Ring {
        base: 80,
        size: 1024,
    };
    c.bench_function("qcom-smem-mailbox/index", |b| {
        b.iter(|| {
            let head = ring.index(black_box(1000)).unwrap();
            (ring.free(head, black_box(40)), ring.split(head, 48))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
