//! Fast-path source selection.
#![allow(missing_docs)]
use charger::{Pack, Point};
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_cpm_model::PROFILE;
fn decisions(c: &mut Criterion) {
    let p = Pack::new(3_900_000, 2_000_000, 24_000, 5_000).unwrap();
    let request = Point {
        uv: 4_250_000,
        ua: 2_500_000,
    };
    c.bench_function("google-cpm/eligible", |b| {
        b.iter(|| {
            black_box(PROFILE.direct).eligible(black_box(p), black_box(request), false, false)
        });
    });
}
criterion_group!(benches, decisions);
criterion_main!(benches);
