//! Ten-slot QBT contact dispatch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use hw::NopHal;
use qbt::{Area, Controller, Policy};
use qbt_model::Model;
fn bench(c: &mut Criterion) {
    let mut gpio = Model::default();
    let mut client = Controller::new(gpio.config().wiring());
    client.start(&mut gpio, &NopHal).unwrap();
    client
        .configure(Policy {
            area: Area {
                left: 0,
                right: 80,
                top: 0,
                bottom: 90,
            },
            events: true,
            ..Policy::DISABLED
        })
        .unwrap();
    let frame = Model::frame(&core::array::from_fn::<_, 10, _>(|i| (i as u8, 30, 55)));
    c.bench_function("qbt_ten_slots", |b| {
        b.iter(|| {
            client
                .touch(&mut gpio, &NopHal, black_box(&frame), |e| {
                    black_box(e);
                })
                .unwrap();
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
