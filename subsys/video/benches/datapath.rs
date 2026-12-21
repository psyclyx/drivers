//! Video frame reservation, dispatch and reference release.
#![allow(missing_docs, reason = "criterion-generated entry points")]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, NopHal, dma::HostDma};
use video::{Queue, Span, Tag};

fn datapath(c: &mut Criterion) {
    let h = NopHal::new();
    let mut q = Queue::<_, 16>::new(HostDma::new([0u8; 4096], BusAddr(0x1000)), 64).unwrap();
    let tag = Tag::new(4, 50_000);
    c.bench_function("video_reference_picture", |b| {
        b.iter(|| {
            let t = q
                .client()
                .reserve(black_box(Span::prefix(4096)), tag)
                .unwrap();
            q.publish(&h, t).unwrap();
            q.complete(&h, t, Span::prefix(4096), tag, true).unwrap();
            q.client().release(t).unwrap();
            black_box(q.update_references(0).unwrap());
        });
    });
}
criterion_group!(benches, datapath);
criterion_main!(benches);
