//! Thermal inventory, temperature and cooling vote dispatch.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use qcom_qmi_thermal::{Action, Limits, Service};
use qmi::{
    Header, Message, Status,
    thermal::{Device, LIST, cooling, sensor},
};
fn bench(c: &mut Criterion) {
    let mut bytes = [0; sensor::MAX_RECEIVE];
    let devices = [Device {
        name: b"sensor",
        maximum: None,
    }; 96];
    let n = Service::Sensor
        .write(
            &mut bytes,
            Header::request(1, LIST),
            Status::OK,
            Some(&devices),
        )
        .unwrap();
    c.bench_function("thermal/list", |b| {
        b.iter(|| {
            let msg = Message::parse(black_box(&bytes[..n])).unwrap();
            Service::Sensor.parse(msg).unwrap().devices().count()
        });
    });
    let limits = Limits {
        low: Some(-10000),
        high: Some(47000),
    };
    c.bench_function("thermal/trip", |b| {
        b.iter(|| black_box(limits).trip(black_box(51000)));
    });
    c.bench_function("thermal/vote", |b| {
        b.iter(|| {
            let req = cooling::Request {
                name: b"cool",
                action: Action::Set(black_box(7)),
            };
            req.write(black_box(&mut bytes), 1).unwrap()
        });
    });
}
criterion_group!(benches, bench);
criterion_main!(benches);
