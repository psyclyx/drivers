//! Current sharing and IRQ packing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use smb1396::{Irq, Limits, Path, Request};
fn bench(c: &mut Criterion) {
    c.bench_function("current share", |b| {
        b.iter(|| {
            Limits::DEVICE.plan(
                Request::for_path(Path::Pps(black_box(3_000_000)), black_box(3_000_000)),
                true,
            )
        });
    });
    c.bench_function("summary", |b| {
        b.iter(|| {
            black_box(Irq {
                first: 0xa5,
                second: 0x81,
            })
            .summary()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
