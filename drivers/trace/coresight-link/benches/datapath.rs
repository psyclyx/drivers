//! Trace port accounting.
#![allow(missing_docs)]
use core::hint::black_box;
use coresight_link::Routes;
use criterion::{Criterion, criterion_group, criterion_main};
fn bench(c: &mut Criterion) {
    let mut r = Routes::new(255).unwrap();
    c.bench_function("trace path", |b| {
        b.iter(|| {
            let port = black_box(3);
            black_box(r.acquire(port).unwrap());
            black_box(r.release(port).unwrap())
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
