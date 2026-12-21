//! Cached temperature and cable notification.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::{Instant, NopHal};
use usbc_cooling::{Controller, Handoff, Trip};
use usbc_cooling_model::{Sensor, TEST};
fn bench(c: &mut Criterion) {
    let mut controller = Controller::new(TEST).unwrap();
    controller.start(&NopHal, Handoff::Open(false)).unwrap();
    let t = Trip::new(60_000, 45_000).unwrap();
    let z = Sensor(Some(48_000));
    c.bench_function("usbc-cooling vote", |b| {
        b.iter(|| black_box(t.read(black_box(&z), 0, controller.demand())));
    });
    c.bench_function("usbc-cooling connection", |b| {
        b.iter(|| {
            controller.connected(black_box(Instant::ZERO), true);
            controller.connected(black_box(Instant::ZERO), false);
            black_box(&controller);
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
