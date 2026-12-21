//! GDSCR status sample.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::ArrayMmio;
use qcom_gdsc::{Config, Controller, regs::PWR_ON};
fn bench(c: &mut Criterion) {
    let m = ArrayMmio::<4>::new();
    m.set_word(0, PWR_ON);
    let d = Controller::new(&m, Config::DIRECT).unwrap();
    c.bench_function("status", |b| b.iter(|| black_box(&d).status()));
}
criterion_group!(benches, bench);
criterion_main!(benches);
