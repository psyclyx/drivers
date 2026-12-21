//! Prepare a split 36-bit bus trace comparator.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_bdu::{Config, Filter, Format, Selector};
fn bench(c: &mut Criterion) {
    let cfg = Config {
        selector: Selector {
            base: 3,
            offset: 4,
            point: 6,
            mux: 2,
        },
        id: coresight::TraceId::new(27).unwrap(),
        filter: Filter {
            path: 0x80,
            ignore_path: 0x7f,
            rdwr: None,
            format: Format::Address {
                value: 0x1_1234_5678,
                ignore: 63,
            },
        },
    };
    c.bench_function("exynos-bdu/image", |b| {
        b.iter(|| black_box(cfg).image());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
