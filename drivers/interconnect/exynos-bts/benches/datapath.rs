//! Bandwidth aggregation and deadline selection.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_bts::{
    Bandwidth, Latency,
    vote::{Client, Fabric, Topology, calculate},
};
fn bench(c: &mut Criterion) {
    let clients = [(
        Client {
            fabric: Fabric::Nocl2aa,
            width: 16,
            realtime: true,
        },
        Bandwidth {
            read: 850_000_000,
            write: 600_000_000,
            peak: 1_200_000_000,
            rt: 550_000_000,
        },
    ); 16];
    let t = Topology {
        mif: 1,
        internal: 2,
        levels: &[],
        noc: true,
    };
    c.bench_function("16 clients", |b| {
        b.iter(|| calculate(black_box(&t), black_box(&clients).iter().copied()));
    });
    c.bench_function("urgent cycles", |b| {
        b.iter(|| {
            black_box(Latency {
                bus1_mhz: 533,
                ns: 840,
            })
            .threshold(120)
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
