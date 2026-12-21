//! Master statistics decoder.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rpm_stats::Version;
fn bench(c: &mut Criterion) {
    let bytes = [0x42; 80];
    c.bench_function("RPM master v2", |b| {
        b.iter(|| Version::V2.decode(black_box(&bytes)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
