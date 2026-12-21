//! Host record decoder and cached sensor access.
#![allow(missing_docs)]
use core::hint::black_box;
use cp_thermal::{Config, Controller, Report};
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
fn bench(c: &mut Criterion) {
    let mut zones = Controller::new(Config::all(9).unwrap()).unwrap();
    zones.start(&NopHal).unwrap();
    c.bench_function("cp_temp_store", |b| {
        b.iter(|| {
            let r = Report::parse(black_box("4 1 23456")).unwrap();
            black_box(zones.report(r).unwrap())
        });
    });
    c.bench_function("cp_get_temp", |b| {
        b.iter(|| black_box(zones.temperature(black_box(4))));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
