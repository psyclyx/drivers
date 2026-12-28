//! Configuration decoding.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_pmic_telemetry::power::{CONFIG_LEN, Config};
fn bench(c: &mut Criterion) {
    let mut raw = [0x88; CONFIG_LEN];
    raw[7] = 3;
    c.bench_function("config", |b| b.iter(|| Config::decode(black_box(&raw))));
}
criterion_group!(benches, bench);
criterion_main!(benches);
