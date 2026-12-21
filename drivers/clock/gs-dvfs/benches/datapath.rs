//! Operating point lookup and vote publication.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use gs_dvfs::{Controller, Map};
use gs_dvfs_model::{Plugin, VOLTAGES};
use hw::{NopHal, hal::block_on};
fn bench(c: &mut Criterion) {
    let map = Map::new(&VOLTAGES, 2).unwrap();
    let d = map.domain(0).unwrap();
    let mut p = Plugin::default();
    let mut driver = Controller::new(d, true);
    block_on(driver.start(&mut p, &NopHal), || panic!()).unwrap();
    c.bench_function("gs-dvfs/operating-point", |b| {
        b.iter(|| d.select(black_box(700_000), black_box(1_350_000)));
    });
    c.bench_function("gs-dvfs/vote", |b| {
        b.iter(|| driver.request(&mut p, black_box(1_000_000)));
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
