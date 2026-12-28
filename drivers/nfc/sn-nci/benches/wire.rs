//! Version decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use sn_nci::{Version, chip};
fn bench(c: &mut Criterion) {
    let report = [2, 0, 0x20, 4, 4, 0xa3, 1, 1, 0x21];
    c.bench_function("sn_reset_report", |b| {
        b.iter(|| Version::from_reset(black_box(&report)));
    });
    c.bench_function("sn_session_reply", |b| {
        b.iter(|| chip::session(black_box(&[0, 4, 0, 0, 0, 0, 0, 0])));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
