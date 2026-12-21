//! Gauge measurements and open-circuit interpolation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_qg::{Range, charge::Curve};
fn bench(c: &mut Criterion) {
    let profile = Curve::new(&[(3_000_000, 0), (3_800_000, 4500), (4_200_000, 10_000)]).unwrap();
    c.bench_function("qg_sample", |b| {
        b.iter(|| Range::A10.sample(black_box(20_000), black_box(0xff00)));
    });
    c.bench_function("qg_soc", |b| {
        b.iter(|| profile.soc(black_box(3_810_000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
