//! Video geometry and packed DMA validation.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, Segment};
use sbwc::{Depth, Format, Layout};
fn bench(c: &mut Criterion) {
    c.bench_function("sbwc_10bit_mapping", |b| {
        b.iter(|| {
            let f = Format::lossless(Depth::Ten, true);
            let image = Layout::video(f, black_box(3840), black_box(2160)).unwrap();
            black_box(
                image
                    .packed(Segment::new(BusAddr(0x1000), 64 << 20))
                    .unwrap(),
            );
        });
    });
}
criterion_group!(datapath, bench);
criterion_main!(datapath);
