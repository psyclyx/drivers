//! Calculate per-link settle and skew fields.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use csi2::{Lanes, Link, Phy};
use exynos_csiphy::{Plan, Profile, Settle};
fn bench(c: &mut Criterion) {
    let l = Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 2_000_000_000).unwrap();
    c.bench_function("exynos_csiphy_trio", |b| {
        b.iter(|| {
            Plan::new(
                black_box(Profile::Dc80),
                black_box(l),
                black_box(Settle::Lpe4),
            )
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
