//! Allocation and release on a fragmented bridge pool.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, NopHal, dma::HostDma, hal::block_on};
use qtee_shmbridge::{Config, Controller, Slot};
use qtee_shmbridge_model::Model;
fn bench(c: &mut Criterion) {
    let mut slots = [Slot::EMPTY; 16];
    let buffer = HostDma::new(vec![0u8; 65536], BusAddr(0x1000));
    let mut f = Model::default();
    let mut bridge = Controller::new(buffer, &mut slots, &mut [], Config::LINUX).unwrap();
    block_on(bridge.start(&mut f, &NopHal), || unreachable!()).unwrap();
    let leases: Vec<_> = (0..16)
        .map(|_| bridge.allocate(&NopHal, 4096).unwrap())
        .collect();
    for l in leases.iter().step_by(2) {
        bridge.free(&NopHal, *l).unwrap();
    }
    c.bench_function("qtee/allocate-release", |b| {
        b.iter(|| {
            let l = black_box(&mut bridge)
                .allocate(&NopHal, black_box(128))
                .unwrap();
            black_box(&mut bridge).free(&NopHal, l).unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
