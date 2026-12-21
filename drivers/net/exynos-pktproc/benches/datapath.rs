//! Queue geometry and receive polling.
#![allow(missing_docs)]
use core::hint::black_box;
use cpif::{Protocol, pktproc::Address};
use criterion::{Criterion, criterion_group, criterion_main};
use exynos_pktproc::{Config, Controller, Downlink, Region, Regions};
use hw::{BusAddr, NopHal, dma::HostDma};

fn bench(c: &mut Criterion) {
    let regions = Regions {
        info: Region::new(0, 64),
        descriptors: Region::new(64, 192),
        buffers: Region::new(256, 2048),
    };
    let cfg = Config {
        base: 0x2000,
        address: Address::Bits32,
        protocol: Protocol::Sit,
        extended: true,
        rx: Some(Downlink::sockets(regions, 1, 256)),
        tx: None,
    };
    let mut engine = Controller::new(HostDma::new([0; 2304], BusAddr(0x1000)), cfg).unwrap();
    engine.prepare(&NopHal).unwrap();
    engine.start(&NopHal).unwrap();
    c.bench_function("CPIF packet queue geometry", |b| {
        b.iter(|| black_box(cfg).layout());
    });
    c.bench_function("CPIF RX idle poll", |b| {
        b.iter(|| black_box(&mut engine).available(&NopHal, 0));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
