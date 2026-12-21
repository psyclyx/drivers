//! Transfer packing and filter selection.
#![allow(missing_docs, reason = "Criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_color::{HORIZONTAL, Precision, pairs, tap};
fn datapath(c: &mut Criterion) {
    c.bench_function("OETF axis", |b| {
        b.iter(|| pairs(black_box(&[511; 48])).fold(0, |a, v| a ^ v));
    });
    c.bench_function("horizontal reduction", |b| {
        b.iter(|| {
            let bank = Precision::Compositor.filter(black_box(168_000));
            HORIZONTAL[bank]
                .iter()
                .flatten()
                .fold(0, |a, v| a ^ tap(*v))
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
