//! Encoding a command and changing the properties of an LPI.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gic_its::{Properties, wire::Command};
use hw::{BusAddr, NopHal, dma::HostDma};
fn bench(c: &mut Criterion) {
    c.bench_function("its/encode", |b| {
        b.iter(|| {
            Command::MapEvent {
                device: black_box(0x1400),
                event: 3,
                lpi: 8195,
                collection: 1,
            }
            .encode()
        });
    });
    let buf = HostDma::new(vec![0u8; 0x1_0000], BusAddr(0x1_0000));
    let Ok(mut p) = Properties::new(buf, 16, 0xa0) else {
        return;
    };
    let hal = NopHal::new();
    c.bench_function("its/unmask", |b| {
        b.iter(|| p.set(&hal, black_box(8200), true));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
