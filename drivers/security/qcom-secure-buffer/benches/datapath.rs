//! Validated batch planning and one ordered assignment.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{BusAddr, NopHal, dma::HostDma, hal::block_on};
use qcom_secure_buffer::{Config, Controller, Vm};
use scm::memory::Region;
fn bench(c: &mut Criterion) {
    let cfg = Config::LINUX;
    let pages: Vec<_> = (0..256u64)
        .map(|i| Region {
            base: 0x10000 + i * 8192,
            size: 4096,
        })
        .collect();
    let host = [cfg.grant(Vm::Host)];
    let next = [cfg.grant(Vm::Lpass), cfg.grant(Vm::Host)];
    let mem = HostDma::new([0; 1024], BusAddr(0x2000));
    let mut client = Controller::new(mem, &pages[..32], &host, cfg).unwrap();
    let mut f = scm_model::Model::default();
    c.bench_function("secure-buffer/batches", |b| {
        b.iter(|| cfg.batches(black_box(&pages)).unwrap().count());
    });
    c.bench_function("secure-buffer/share-and-restore", |b| {
        b.iter(|| {
            block_on(
                client.assign(&mut f, &NopHal, black_box(&next)),
                || unreachable!(),
            )
            .unwrap();
            block_on(client.stop(&mut f, &NopHal), || unreachable!()).unwrap();
            f.calls.clear();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
