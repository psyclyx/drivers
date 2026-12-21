//! Throughput policy and region validation.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{Instant, time::ms};
use s51xx_power::{Monitor, Policy, memory::Region};

fn bench(c: &mut Criterion) {
    c.bench_function("sample", |b| {
        b.iter(|| {
            let mut m = Monitor::new(Instant::ZERO, 10, 500).unwrap();
            m.add(black_box(1_000_000));
            m.sample(Instant::ZERO + ms(10), Policy::LINUX)
        });
    });
    c.bench_function("window", |b| {
        b.iter(|| black_box(Region::identity(0x4_1000, 4096)).valid(4096, 36));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
