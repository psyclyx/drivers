//! RPMB frame encoding and route validation.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use rpmb::{Frame, Geometry, Plan};
fn datapath(c: &mut Criterion) {
    c.bench_function("RPMB encode write frame", |b| {
        b.iter(|| Frame::write(42, 1, 23, black_box(&[7; 256])));
    });
    let batch = vec![Frame::write(4, 16, 24, &[7; 256]); 16];
    c.bench_function("RPMB validate 16 writes", |b| {
        b.iter(|| Plan::new(Geometry::ufs(1, 512, 32), black_box(&batch), 1));
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
