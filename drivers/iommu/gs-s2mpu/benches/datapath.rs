//! Table permission lookup and granular update.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_s2mpu::{Domain, Granule, Permission};
use hw::{BusAddr, dma::HostDma};
fn bench(c: &mut Criterion) {
    let mut d = Domain::new(1, Granule::K64);
    d.give(0, HostDma::new(vec![0; 8192], BusAddr(0))).unwrap();
    let f = d.protect(0, 65536, Permission::Read).unwrap();
    d.complete(f).unwrap();
    c.bench_function("permission", |b| {
        b.iter(|| black_box(d.permission(black_box(733))));
    });
    let mut write = false;
    c.bench_function("protect 64K", |b| {
        b.iter(|| {
            write = !write;
            let f = d
                .protect(
                    65536,
                    65536,
                    if write {
                        Permission::Write
                    } else {
                        Permission::None
                    },
                )
                .unwrap();
            d.complete(black_box(f)).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
