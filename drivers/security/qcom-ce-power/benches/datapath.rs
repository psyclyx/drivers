//! Cost of configuring an aliased host power request.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use qcom_ce_power::{Client, Clock, Clocks, Config, Controller};
fn plan(c: &mut Criterion) {
    c.bench_function("ce first vote", |b| {
        b.iter(|| {
            let id = black_box(7u16);
            let mut clocks = Clocks::branches(Clock::gate(id), id, id);
            clocks.source = Some(Clock::rate(id, 100_000_000));
            let mut p = Controller::new(Config::host(clocks)).unwrap();
            p.acquire(&NopHal, Client::new(0).unwrap()).unwrap();
            black_box(p.pending())
        });
    });
}
criterion_group!(benches, plan);
criterion_main!(benches);
