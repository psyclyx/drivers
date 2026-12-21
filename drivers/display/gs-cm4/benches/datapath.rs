//! Mode programming and TE2 command packing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_cm4::{Mode, Resolution, Revision, Scan, Settings, Te, Te2, command::Group};
fn bench(c: &mut Criterion) {
    let settings = Settings::new(Mode {
        resolution: Resolution::Wqhd,
        scan: Scan::Variable(Te::Hz240),
    });
    c.bench_function("CM4 drive settings", |b| {
        b.iter(|| Group::features(black_box(settings), Revision::Mp, None));
    });
    c.bench_function("CM4 TE2", |b| {
        b.iter(|| Group::te2(black_box(Te2::Changeable), 32, 87));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
