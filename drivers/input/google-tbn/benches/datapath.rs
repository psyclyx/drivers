//! Packed wake report and local shared-bus transitions.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use google_tbn::{Config, Controller, Demand, Event, Gesture, Owner, wire::MAX_EVENT};
use hw::NopHal;
fn bench(c: &mut Criterion) {
    let mut bytes = [0; MAX_EVENT];
    let n = Event::Gesture(Gesture {
        id: 20,
        status: 0,
        x: 42,
        y: 88,
        major: 7,
        minor: 3,
        angle: -2,
    })
    .encode(&mut bytes);
    c.bench_function("lptw_event", |b| {
        b.iter(|| Event::parse(black_box(&bytes[..n])).unwrap());
    });
    let mut ctrl = Controller::new(Config {
        capacity: 2,
        ..Config::LINUX
    })
    .unwrap();
    ctrl.register().unwrap();
    let b = ctrl.register().unwrap();
    ctrl.handoff(&NopHal, Owner::Host).unwrap();
    c.bench_function("local_release_reacquire", |runner| {
        runner.iter(|| {
            for op in [Demand::Release(b), Demand::Acquire(b)] {
                black_box(ctrl.begin(&NopHal, black_box(op)).unwrap().unwrap());
            }
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
