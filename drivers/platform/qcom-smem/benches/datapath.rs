//! Payload lookup under an uncontended hardware lock.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{ArrayMmio, BusAddr, NopHal, dma::HostDma, hal::block_on};
use qcom_smem::{Config, Controller, Target};
use qcom_smem_model::firmware;
fn bench(c: &mut Criterion) {
    let mut memory = vec![0; 16384];
    firmware::partitioned(&mut memory, &[1], 512);
    let mut smem = Controller::new(
        ArrayMmio::<1>::new(),
        HostDma::new(memory, BusAddr(0)),
        Config::APPS,
    )
    .unwrap();
    block_on(smem.start(&NopHal), || {}).unwrap();
    let t = Target::Private(1);
    for id in 8..24 {
        block_on(smem.allocate(&NopHal, t, id, 16), || {}).unwrap();
    }
    c.bench_function("qcom-smem/lookup-16", |b| {
        b.iter(|| block_on(smem.get(&NopHal, t, black_box(23)), || {}).unwrap());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
