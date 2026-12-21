//! Checked split image placement.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, Segment};
use s10b::{Layout, Packing, Sampling};
fn bench(c: &mut Criterion) {
    c.bench_function("s10b_storage", |b| {
        b.iter(|| {
            let layout = Layout::new(
                black_box(3840),
                black_box(2160),
                Sampling::Yuv420,
                Packing::Separate,
            )
            .unwrap();
            black_box(
                layout
                    .packed(Segment::new(BusAddr(1 << 32), u32::MAX))
                    .unwrap(),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
