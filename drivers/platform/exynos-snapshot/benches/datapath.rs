//! Record encoding and per-lane indexing.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_snapshot::{Event, Format, Kind, events::MAX_RECORD};
fn bench(c: &mut Criterion) {
    let mut storage = [0; MAX_RECORD];
    c.bench_function("exynos-snapshot/record", |b| {
        b.iter(|| {
            let event = Event::Irq {
                number: 142,
                function: 0x1000,
                descriptor: 0x3400,
                flag: 1,
            };
            black_box(black_box(event).encode(6, 100, &mut storage).unwrap());
        });
    });
    c.bench_function("exynos-snapshot/slot", |b| {
        b.iter(|| {
            black_box(
                Format::ZUMA
                    .array(black_box(Kind::Frequency))
                    .address(13, 407),
            )
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
