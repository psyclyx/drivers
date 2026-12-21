//! Available word probe over zeroed MMIO.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_rng::{Config, Controller};
fn bench(c: &mut Criterion) {
    let h = hw::NopHal::new();
    let mut rng = Controller::new(hw::testing::ZeroMmio, Config::HOLI);
    rng.start(&h).unwrap();
    c.bench_function("PRNG empty FIFO", |b| {
        b.iter(|| black_box(&mut rng).try_word());
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
