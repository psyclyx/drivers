//! Shared queue exchange.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_acpm_model::{CONFIG, Firmware, bind};
use sim::{DMA_BASE, Sim};
fn bench(c: &mut Criterion) {
    let sim = Sim::new(Firmware::default(), DMA_BASE);
    let mut ctl = bind(sim.mmio(), CONFIG).unwrap();
    ctl.start(&sim).unwrap();
    let mut channel = ctl.channel::<4, _>(3, &sim).unwrap();
    c.bench_function("acpm round trip", |b| {
        b.iter(|| {
            let tag = channel.submit(black_box(&[0x1234, 0, 0, 0])).unwrap();
            let message = channel.take().unwrap();
            black_box((tag, message))
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
